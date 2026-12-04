package org.firstinspires.ftc.teamcode.arch.op;

import android.content.Context;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.IOException;
import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.Enumeration;
import java.util.HashSet;
import java.util.LinkedHashSet;
import java.util.List;

import dalvik.system.BaseDexClassLoader;
import dalvik.system.DexFile;

public abstract class OpObject extends OpMode {
    private static final String TAG = "OpObject";

    /*-------------------------------------------------------------
     * Static logic
     * -------------------------------------------------------------*/
    private final static LinkedHashSet<OpBehavior> s_globalBehaviors = new LinkedHashSet<>();
    private static OpObject s_current = null;
    private static boolean s_scanned = false;

    public static void RegisterGlobalBehavior(OpBehavior behavior){
        if (behavior != null) {
            s_globalBehaviors.add(behavior);
        }
    }
    public final void UnregisterGlobalBehavior(OpBehavior behavior) {
        if(behavior != null && behavior.m_object == this) {
            s_globalBehaviors.remove(behavior);
            behavior.m_object = null;
        }
    }

    static {
        scanGlobalBehaviors();
    }

    private static synchronized void scanGlobalBehaviors() {
        if (s_scanned) {
            return;
        }
        s_scanned = true;

        ClassLoader classLoader = OpObject.class.getClassLoader();
        if (classLoader == null) {
            Context context = AppUtil.getDefContext();
            if (context != null) {
                classLoader = context.getClassLoader();
            }
        }
        if (classLoader == null) {
            return;
        }

        // 支援 MultiDex 與 SlothClassLoader：從 BaseDexClassLoader 的 pathList 取得所有已載入的 DexFile
        List<DexFile> loadedDexFiles = collectLoadedDexFiles(classLoader);
        if (!loadedDexFiles.isEmpty()) {
            for (DexFile df : loadedDexFiles) {
                scanDexFile(df, classLoader);
            }
            return;
        }

        // Fallback：若無法透過反射取得 dexElements，退回掃描主 APK
        try {
            Context context = AppUtil.getDefContext();
            if (context != null) {
                DexFile df = new DexFile(context.getPackageCodePath());
                try {
                    scanDexFile(df, classLoader);
                } finally {
                    df.close();
                }
            }
        } catch (IOException e) {
            RobotLog.ee(TAG, e, "Failed to scan DexFile for global OpBehaviors");
        }
    }

    private static List<DexFile> collectLoadedDexFiles(ClassLoader startLoader) {
        List<DexFile> result = new ArrayList<>();
        HashSet<DexFile> seen = new HashSet<>();

        for (ClassLoader cl = startLoader; cl != null; cl = cl.getParent()) {
            if (!(cl instanceof BaseDexClassLoader)) {
                continue;
            }
            try {
                Field pathListField = BaseDexClassLoader.class.getDeclaredField("pathList");
                pathListField.setAccessible(true);
                Object pathList = pathListField.get(cl);
                if (pathList == null) {
                    continue;
                }

                Field dexElementsField = pathList.getClass().getDeclaredField("dexElements");
                dexElementsField.setAccessible(true);
                Object[] dexElements = (Object[]) dexElementsField.get(pathList);
                if (dexElements == null) {
                    continue;
                }

                for (Object element : dexElements) {
                    if (element == null) {
                        continue;
                    }
                    Field dexFileField = element.getClass().getDeclaredField("dexFile");
                    dexFileField.setAccessible(true);
                    Object dexFileObj = dexFileField.get(element);
                    if (dexFileObj instanceof DexFile) {
                        DexFile df = (DexFile) dexFileObj;
                        if (seen.add(df)) {
                            result.add(df);
                        }
                    }
                }
            } catch (Throwable t) {
                RobotLog.ww(TAG, t, "Failed to inspect BaseDexClassLoader");
            }
        }
        return result;
    }

    private static void scanDexFile(DexFile df, ClassLoader classLoader) {
        Enumeration<String> iter = df.entries();
        if (iter == null) {
            return;
        }
        while (iter.hasMoreElements()) {
            String className = iter.nextElement();
            // 只掃描 teamcode 套件底下的類別，並跳過內部類別 (名稱含 $)
            if (!className.startsWith("org.firstinspires.ftc.teamcode") || className.contains("$")) {
                continue;
            }

            try {
                // 1. 先載入類別結構但不執行 static 區塊 (initialize = false)
                Class<?> clazz = Class.forName(className, false, classLoader);

                // 2. 檢查是否為 OpBehavior 的具體子類別（排除抽象類別與接口）
                if (OpBehavior.class.isAssignableFrom(clazz)
                        && !java.lang.reflect.Modifier.isAbstract(clazz.getModifiers())) {
                    // 3. 正式初始化該類別 (initialize = true)，觸發其 static { RegisterGlobalBehavior(...); }
                    Class.forName(className, true, classLoader);
                }
            } catch (Throwable ignored) {
                // 使用 Throwable 避免因為單一類別載入錯誤 (Error/Exception) 導致整個 App 崩潰
            }
        }
    }

    /*-------------------------------------------------------------
    * Instance logic
    * -------------------------------------------------------------*/
    private final HashSet<OpBehavior> m_behaviors = new HashSet<>();
    private final HashSet<OpBehavior> m_initializedBehaviors = new HashSet<>();

    public abstract void Init();
    public abstract void Start();
    public abstract void Loop();
    public abstract void Stop();
    @Override
    public final void init() {
        scanGlobalBehaviors();
        s_current = this;
        m_behaviors.clear();
        m_initializedBehaviors.clear();

        // 1. 綁定所有全域子系統
        for (OpBehavior behavior : s_globalBehaviors) {
            behavior.m_object = this;
        }

        // 2. 初始化所有全域子系統
        for (OpBehavior behavior : s_globalBehaviors) {
            telemetry.addLine("init sub-system "
                    + behavior.getClass().getSimpleName());

            behavior.Init();
            m_initializedBehaviors.add(behavior);
        }

        // 3. 初始化 OpMode
        Init();

        // 4. 初始化區域 Behavior 與在 Init() 期間才載入的全域子系統
        for (OpBehavior behavior : s_globalBehaviors) {
            if (!m_initializedBehaviors.contains(behavior)) {
                behavior.m_object = this;
                telemetry.addLine("init sub-system "
                        + behavior.getClass().getSimpleName());
                behavior.Init();
                m_initializedBehaviors.add(behavior);
            }
        }
        for (OpBehavior behavior : m_behaviors) {
            if (!m_initializedBehaviors.contains(behavior)) {
                behavior.Init();
                m_initializedBehaviors.add(behavior);
            }
        }
    }

    @Override
    public final void start() {
        Start();
        for (OpBehavior behavior : m_behaviors) {
            if (!s_globalBehaviors.contains(behavior)) {
                behavior.Start();
            }
        }
        for (OpBehavior globalBehavior : s_globalBehaviors) {
            globalBehavior.Start();
        }
    }

    @Override
    public final void loop() {
        Loop();
        for (OpBehavior behavior : m_behaviors) {
            if (!s_globalBehaviors.contains(behavior)) {
                behavior.Loop();
            }
        }
        for (OpBehavior globalBehavior : s_globalBehaviors) {
            globalBehavior.Loop();
        }
    }

    @Override
    public final void stop() {
        Stop();
        for (OpBehavior behavior : m_behaviors) {
            if (!s_globalBehaviors.contains(behavior)) {
                behavior.Stop();
                behavior.m_object = null;
            }
        }
        m_behaviors.clear();
        for (OpBehavior globalBehavior : s_globalBehaviors) {
            globalBehavior.Stop();
            globalBehavior.m_object = null;
        }
        m_initializedBehaviors.clear();
        s_current = null;
    }

    public final void RegisterBehavior(OpBehavior behavior) {
        if (behavior == null || s_globalBehaviors.contains(behavior)) {
            return;
        }
        behavior.m_object = this;
        m_behaviors.add(behavior);
    }

    public final void UnregisterBehavior(OpBehavior behavior) {
        if(behavior != null && behavior.m_object == this) {
            m_behaviors.remove(behavior);
            behavior.m_object = null;
        }
    }
}
