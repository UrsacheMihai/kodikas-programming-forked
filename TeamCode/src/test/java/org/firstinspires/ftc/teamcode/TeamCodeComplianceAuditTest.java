package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.Gamepad;
import java.io.File;
import java.io.IOException;
import java.lang.reflect.Method;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.opmodes.calibration.CalibrationOpMode;
import org.firstinspires.ftc.teamcode.subsystems.BioBuzzRobot;
import org.firstinspires.ftc.teamcode.subsystems.IntakeTransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotState;
import org.junit.Test;
import org.kodikas.ftclib.hardware.TelemetryCompact;

public class TeamCodeComplianceAuditTest {

    private static final int ZERO = 0;
    private static final int ONE = 1;
    private static final int NOT_FOUND = -1;
    private static final char SLASH_CHAR = '/';
    private static final char STAR_CHAR = '*';
    private static final char OPEN_BRACE_CHAR = '{';
    private static final char CLOSE_BRACE_CHAR = '}';
    private static final String METHOD_ON_LOOP = "void onLoop(";
    private static final String METHOD_ON_START = "void onStart(";
    private static final String TOKEN_STEP_INIT_LOOP_SERVO_TRIM = "stepInitLoopServoTrim";
    private static final String TOKEN_COMPLETE_SERVO_SOFT_START = "completeServoSoftStart";
    private static final String FORBIDDEN_CALIBRATION_STORE_TOKEN = "CalibrationStore";
    private static final String LINE_COMMENT_TOKEN = new String(new char[] {SLASH_CHAR, SLASH_CHAR});
    private static final String BLOCK_OPEN_TOKEN = new String(new char[] {SLASH_CHAR, STAR_CHAR});
    private static final String BLOCK_CLOSE_TOKEN = new String(new char[] {STAR_CHAR, SLASH_CHAR});
    private static final String JAVA_EXTENSION = ".java";
    private static final String TEAMCODE_MAIN_REL = "TeamCode/src/main/java";
    private static final String TEAMCODE_TEST_REL = "TeamCode/src/test/java";
    private static final String FTCLIB_MAIN_REL = "ftc-lib/src/main/java";
    private static final String FTCLIB_LOCAL_MAIN_REL = "../ftc-lib/src/main/java";
    private static final String LOCAL_MAIN_REL = "src/main/java";
    private static final String LOCAL_TEST_REL = "src/test/java";
    private static final String TELEOP_FILE_TEAMCODE_REL =
            "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/BioBuzzTeleOp.java";
    private static final String TELEOP_FILE_LOCAL_REL =
            "src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/BioBuzzTeleOp.java";
    private static final String CONTROLS_FILE_TEAMCODE_REL =
            "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/ControlsConfig.java";
    private static final String CONTROLS_FILE_LOCAL_REL =
            "src/main/java/org/firstinspires/ftc/teamcode/config/ControlsConfig.java";
    private static final String COMMANDS_DIR_TEAMCODE_REL =
            "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/commands";
    private static final String COMMANDS_DIR_LOCAL_REL =
            "src/main/java/org/firstinspires/ftc/teamcode/commands";
    private static final String AUTO_DIR_TEAMCODE_REL =
            "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/auto";
    private static final String AUTO_DIR_LOCAL_REL =
            "src/main/java/org/firstinspires/ftc/teamcode/opmodes/auto";
    private static final String FORBIDDEN_NIO_FILE_IMPORT = "java.nio.file";

    private static final String[] REQUIRED_TELEOP_CALLS = new String[] {
            "ControlsConfig.readForward(gamepad1)",
            "ControlsConfig.readStrafe(gamepad1)",
            "ControlsConfig.readTurn(gamepad1)",
            "ControlsConfig.isSlowModePressed(gamepad1)",
            "ControlsConfig.isIntakePressed(gamepad1)",
            "ControlsConfig.isPlowPressed(gamepad1)",
            "ControlsConfig.isShootPressed(gamepad1)",
            "ControlsConfig.isHiveTogglePressed(gamepad1)"
    };

    private static final String[] REQUIRED_CONTROLS_CONFIG_BINDINGS = new String[] {
            "StickAxis.LEFT_STICK_Y",
            "StickAxis.LEFT_STICK_X",
            "StickAxis.RIGHT_STICK_X",
            "GamepadButton.RIGHT_BUMPER",
            "GamepadButton.CROSS",
            "GamepadButton.CIRCLE",
            "GamepadButton.TRIANGLE",
            "GamepadTrigger.RIGHT_TRIGGER"
    };

    private static final String[] FORBIDDEN_TELEOP_SUBSTRINGS = new String[] {
            "gamepad2",
            "square",
            "left_bumper",
            "left_trigger",
            "dpad_"
    };

    private static final String[] FORBIDDEN_TELEOP_DOT_FIELDS = new String[] {
            "share",
            "options",
            "touchpad",
            "ps",
            "back",
            "start",
            "a",
            "b",
            "x",
            "y"
    };

    private static final String[] FORBIDDEN_TIMER_TOKENS = new String[] {
            "ElapsedTime",
            "Thread.sleep",
            "sleep(",
            "waitSeconds",
            "System.currentTimeMillis",
            "System.nanoTime"
    };

    private static final String[] SUBSYSTEM_CLASS_NAMES = new String[] {
            "LocalizationSubsystem",
            "VisionSubsystem",
            "TurretSubsystem",
            "DrivetrainSubsystem",
            "IntakeTransferSubsystem"
    };

    private static final int WARMUP_TICKS = 15000;
    private static final int MEASURED_TICKS = 1000;
    private static final int CAL_WARMUP_TICKS_PER_PAGE = 3000;
    private static final int CAL_MEASURED_TICKS_PER_PAGE = 250;
    private static final double CAL_HOT_LOOP_DT_SEC = 0.020;
    private static final double CAL_COLOR_DIST_MM = 25.0;
    private static final float CAL_COLOR_YELLOW_R = 0.9f;
    private static final float CAL_COLOR_YELLOW_G = 0.7f;
    private static final float CAL_COLOR_YELLOW_B = 0.1f;
    private static final int TWO = 2;
    private static final int TWO_DECIMALS = 2;
    private static final int ONE_DECIMAL = 1;
    private static final long ZERO_ALLOCATED_BYTES = 0L;
    private static final double HOT_LOOP_DT_SEC = 1.0 / 150.0;
    private static final String FTCLIB_HARDWARE_SEGMENT = "hardware";
    private static final String[] FORBIDDEN_FTCLIB_SEASON_TOKENS = new String[] {
            "biobuzz",
            "pollen",
            "hive",
            "plow",
            "seesaw"
    };
    private static final String[] FORBIDDEN_FTCLIB_SDK_TOKENS = new String[] {
            "com.qualcomm.",
            "org.firstinspires."
    };
    private static final Pattern STRING_OR_CHAR_LITERAL_PATTERN =
            Pattern.compile("\"(?:\\\\.|[^\"\\\\])*\"|'(?:\\\\.|[^'\\\\])*'");
    private static final Pattern STATIC_FINAL_DECL_PATTERN =
            Pattern.compile("(?s)\\b(?:private|public|protected)?\\s*static\\s+final\\b[^;]*;");
    private static final Pattern BARE_NUMBER_PATTERN =
            Pattern.compile("(?<![A-Za-z0-9_$])\\d+(?:\\.\\d+)?(?:[eE][+-]?\\d+)?[fFdDlL]?(?![A-Za-z0-9_$])");

    @Test
    public void verifyZeroCommentsAcrossTeamCodeJavaSources() throws IOException {
        List<File> javaFiles = new ArrayList<>();
        collectJavaFiles(resolveDirectory(TEAMCODE_MAIN_REL, LOCAL_MAIN_REL), javaFiles);
        collectJavaFiles(resolveDirectory(TEAMCODE_TEST_REL, LOCAL_TEST_REL), javaFiles);

        assertTrue(javaFiles.size() > ZERO);

        for (int i = ZERO; i < javaFiles.size(); i++) {
            File file = javaFiles.get(i);
            String source = new String(Files.readAllBytes(file.toPath()), StandardCharsets.UTF_8);
            assertFalse(
                    file.getPath(),
                    source.contains(LINE_COMMENT_TOKEN));
            assertFalse(
                    file.getPath(),
                    source.contains(BLOCK_OPEN_TOKEN));
            assertFalse(
                    file.getPath(),
                    source.contains(BLOCK_CLOSE_TOKEN));
        }
    }

    @Test
    public void verifyZeroInterSubsystemReferences() throws IOException {
        File mainRoot = resolveDirectory(TEAMCODE_MAIN_REL, LOCAL_MAIN_REL);
        List<File> javaFiles = new ArrayList<>();
        collectJavaFiles(mainRoot, javaFiles);

        int auditedSubsystems = ZERO;
        for (int i = ZERO; i < javaFiles.size(); i++) {
            File file = javaFiles.get(i);
            String fileName = file.getName();
            String ownClassName = fileName.endsWith(JAVA_EXTENSION)
                    ? fileName.substring(ZERO, fileName.length() - JAVA_EXTENSION.length())
                    : fileName;

            if (!isSubsystemClass(ownClassName)) {
                continue;
            }
            auditedSubsystems += ONE;
            String source = new String(Files.readAllBytes(file.toPath()), StandardCharsets.UTF_8);
            for (int j = ZERO; j < SUBSYSTEM_CLASS_NAMES.length; j++) {
                String otherClass = SUBSYSTEM_CLASS_NAMES[j];
                if (otherClass.equals(ownClassName)) {
                    continue;
                }
                assertFalse(
                        ownClassName + " must not reference " + otherClass,
                        source.contains(otherClass));
            }
        }
        assertEquals(SUBSYSTEM_CLASS_NAMES.length, auditedSubsystems);
    }

    @Test
    public void verifyBioBuzzTeleOpBindsSevenOfficialControls() throws IOException {
        File teleOpFile = resolveFile(TELEOP_FILE_TEAMCODE_REL, TELEOP_FILE_LOCAL_REL);
        File controlsFile = resolveFile(CONTROLS_FILE_TEAMCODE_REL, CONTROLS_FILE_LOCAL_REL);
        assertTrue(teleOpFile.isFile());
        assertTrue(controlsFile.isFile());
        String source = new String(Files.readAllBytes(teleOpFile.toPath()), StandardCharsets.UTF_8);
        String controlsSource = new String(Files.readAllBytes(controlsFile.toPath()), StandardCharsets.UTF_8);
        String onLoopBody = extractMethodBody(source, METHOD_ON_LOOP);
        String onStartBody = extractMethodBody(source, METHOD_ON_START);

        for (int i = ZERO; i < REQUIRED_TELEOP_CALLS.length; i++) {
            String required = REQUIRED_TELEOP_CALLS[i];
            assertTrue(
                    "BioBuzzTeleOp.onLoop must delegate to " + required,
                    onLoopBody.contains(required));
        }

        for (int i = ZERO; i < REQUIRED_CONTROLS_CONFIG_BINDINGS.length; i++) {
            String binding = REQUIRED_CONTROLS_CONFIG_BINDINGS[i];
            assertTrue(
                    "ControlsConfig must define " + binding,
                    controlsSource.contains(binding));
        }

        for (int i = ZERO; i < FORBIDDEN_TELEOP_SUBSTRINGS.length; i++) {
            String forbidden = FORBIDDEN_TELEOP_SUBSTRINGS[i];
            assertFalse(
                    "BioBuzzTeleOp.onLoop must not reference " + forbidden,
                    onLoopBody.contains(forbidden));
        }

        for (int i = ZERO; i < FORBIDDEN_TELEOP_DOT_FIELDS.length; i++) {
            String field = FORBIDDEN_TELEOP_DOT_FIELDS[i];
            Pattern dotFieldPattern = Pattern.compile("\\.\\s*" + field + "\\b");
            assertFalse(
                    "BioBuzzTeleOp.onLoop must not reference ." + field,
                    dotFieldPattern.matcher(onLoopBody).find());
        }

        assertFalse(
                "BioBuzzTeleOp must not reference stepInitLoopServoTrim",
                source.contains(TOKEN_STEP_INIT_LOOP_SERVO_TRIM));
        assertTrue(
                "BioBuzzTeleOp.onStart must complete servo soft-start",
                onStartBody.contains(TOKEN_COMPLETE_SERVO_SOFT_START));

        List<File> teamCodeMainFiles = new ArrayList<>();
        collectJavaFiles(resolveDirectory(TEAMCODE_MAIN_REL, LOCAL_MAIN_REL), teamCodeMainFiles);
        assertTrue(teamCodeMainFiles.size() > ZERO);
        for (int i = ZERO; i < teamCodeMainFiles.size(); i++) {
            File mainFile = teamCodeMainFiles.get(i);
            String mainSource = new String(
                    Files.readAllBytes(mainFile.toPath()),
                    StandardCharsets.UTF_8);
            assertFalse(
                    mainFile.getPath() + " must not reference CalibrationStore",
                    mainSource.contains(FORBIDDEN_CALIBRATION_STORE_TOKEN));
        }
    }

    @Test
    public void verifyZeroJavaNioFileImportsAcrossMainSources() throws IOException {
        List<File> mainFiles = new ArrayList<>();
        collectJavaFiles(resolveDirectory(TEAMCODE_MAIN_REL, LOCAL_MAIN_REL), mainFiles);
        collectJavaFiles(resolveDirectory(FTCLIB_MAIN_REL, FTCLIB_LOCAL_MAIN_REL), mainFiles);
        assertTrue(mainFiles.size() > ZERO);

        for (int i = ZERO; i < mainFiles.size(); i++) {
            File file = mainFiles.get(i);
            String source = new String(Files.readAllBytes(file.toPath()), StandardCharsets.UTF_8);
            assertFalse(
                    file.getPath() + " must not import java.nio.file (Android API 25 crash)",
                    source.contains(FORBIDDEN_NIO_FILE_IMPORT));
        }
    }

    @Test
    public void verifyZeroHotLoopHeapAllocationsViaThreadMxBean() throws Exception {
        TelemetryCompact compact = new TelemetryCompact(
                null,
                TelemetryCompact.DEFAULT_TRANSMISSION_INTERVAL_MS);
        BioBuzzRobot robot = new BioBuzzRobot(
                null,
                null,
                FieldConfig.Alliance.RED,
                FieldConfig.POSE_NUMBER_GARDEN,
                false);
        RobotState rs = robot.getRobotState();

        for (int i = ZERO; i < WARMUP_TICKS; i++) {
            robot.tick(HOT_LOOP_DT_SEC);
            compact.advanceClockSeconds(HOT_LOOP_DT_SEC);
            if (compact.beginTick()) {
                compact.addPose2d("Pose", rs.pose);
                compact.addInt("Pollen", rs.pollenCount);
                compact.addDouble("Batt", rs.batteryVoltage, TWO_DECIMALS);
                compact.addDouble("LoopHz", rs.loopHz, ONE_DECIMAL);
                compact.commitTick();
            }
        }

        Class<?> mgmtFactoryClass = Class.forName("java.lang.management.ManagementFactory");
        Object threadMx = mgmtFactoryClass.getMethod("getThreadMXBean").invoke(null);
        Class<?> sunThreadMxClass = Class.forName("com.sun.management.ThreadMXBean");
        assertTrue((Boolean) sunThreadMxClass.getMethod("isThreadAllocatedMemorySupported").invoke(threadMx));
        if (!(Boolean) sunThreadMxClass.getMethod("isThreadAllocatedMemoryEnabled").invoke(threadMx)) {
            sunThreadMxClass.getMethod("setThreadAllocatedMemoryEnabled", boolean.class)
                    .invoke(threadMx, Boolean.TRUE);
        }
        Method getAllocBytes = sunThreadMxClass.getMethod("getThreadAllocatedBytes", long.class);
        long tid = Thread.currentThread().getId();
        Object[] tidArgs = new Object[] {Long.valueOf(tid)};
        long calibrateA = (Long) getAllocBytes.invoke(threadMx, tidArgs);
        long calibrateB = (Long) getAllocBytes.invoke(threadMx, tidArgs);
        long invokeBoxingOverheadBytes = calibrateB - calibrateA;

        long beforeBytes = (Long) getAllocBytes.invoke(threadMx, tidArgs);

        for (int i = ZERO; i < MEASURED_TICKS; i++) {
            robot.tick(HOT_LOOP_DT_SEC);
            compact.advanceClockSeconds(HOT_LOOP_DT_SEC);
            if (compact.beginTick()) {
                compact.addPose2d("Pose", rs.pose);
                compact.addInt("Pollen", rs.pollenCount);
                compact.addDouble("Batt", rs.batteryVoltage, TWO_DECIMALS);
                compact.addDouble("LoopHz", rs.loopHz, ONE_DECIMAL);
                compact.commitTick();
            }
        }

        long afterBytes = (Long) getAllocBytes.invoke(threadMx, tidArgs);
        long allocatedBytes = (afterBytes - beforeBytes) - invokeBoxingOverheadBytes;
        assertEquals(
                "Steady-state BioBuzzRobot.tick + TelemetryCompact allocated bytes across 1000 ticks",
                ZERO_ALLOCATED_BYTES,
                allocatedBytes);
    }

    @Test
    public void verifyZeroCalibrationOpModeHotLoopHeapAllocationsViaThreadMxBean() throws Exception {
        CalibrationOpMode opMode = new CalibrationOpMode();
        opMode.telemetry = null;
        Gamepad gamepad = new Gamepad();
        opMode.setGamepadForTest(gamepad);
        opMode.setPinpointProbeForTest(new CalibrationOpMode.PinpointProbe() {
            @Override
            public void update() {
            }

            @Override
            public int getEncoderX() {
                return ZERO;
            }

            @Override
            public int getEncoderY() {
                return ZERO;
            }

            @Override
            public double getUnwrappedHeadingRad() {
                return ZERO_ALLOCATED_BYTES;
            }

            @Override
            public void reset() {
            }
        });
        opMode.setColorProbeForTest(new IntakeTransferSubsystem.ColorProximityProbe() {
            @Override
            public double readDistanceMm() {
                return CAL_COLOR_DIST_MM;
            }

            @Override
            public void readNormalizedRgbInto(float[] outRgb) {
                outRgb[ZERO] = CAL_COLOR_YELLOW_R;
                outRgb[ONE] = CAL_COLOR_YELLOW_G;
                outRgb[TWO] = CAL_COLOR_YELLOW_B;
            }
        });
        opMode.initialize();
        opMode.startMatch();

        CalibrationOpMode.InspectorPage[] pages = CalibrationOpMode.InspectorPage.values();
        for (int p = ZERO; p < pages.length; p++) {
            opMode.setActivePage(pages[p]);
            if (pages[p] == CalibrationOpMode.InspectorPage.SERVOS_AND_MOTORS_POWER_INSPECTOR) {
                opMode.setSelectedMotor(CalibrationOpMode.MotorTarget.DRIVE_STICK_LIVE);
            }
            for (int i = ZERO; i < CAL_WARMUP_TICKS_PER_PAGE; i++) {
                opMode.tickLoop(CAL_HOT_LOOP_DT_SEC);
            }
        }

        Class<?> mgmtFactoryClass = Class.forName("java.lang.management.ManagementFactory");
        Object threadMx = mgmtFactoryClass.getMethod("getThreadMXBean").invoke(null);
        Class<?> sunThreadMxClass = Class.forName("com.sun.management.ThreadMXBean");
        assertTrue((Boolean) sunThreadMxClass.getMethod("isThreadAllocatedMemorySupported").invoke(threadMx));
        if (!(Boolean) sunThreadMxClass.getMethod("isThreadAllocatedMemoryEnabled").invoke(threadMx)) {
            sunThreadMxClass.getMethod("setThreadAllocatedMemoryEnabled", boolean.class)
                    .invoke(threadMx, Boolean.TRUE);
        }
        Method getAllocBytes = sunThreadMxClass.getMethod("getThreadAllocatedBytes", long.class);
        long tid = Thread.currentThread().getId();
        Object[] tidArgs = new Object[] {Long.valueOf(tid)};
        long calibrateA = (Long) getAllocBytes.invoke(threadMx, tidArgs);
        long calibrateB = (Long) getAllocBytes.invoke(threadMx, tidArgs);
        long invokeBoxingOverheadBytes = calibrateB - calibrateA;

        long totalAllocatedBytes = ZERO_ALLOCATED_BYTES;
        for (int p = ZERO; p < pages.length; p++) {
            opMode.setActivePage(pages[p]);
            if (pages[p] == CalibrationOpMode.InspectorPage.SERVOS_AND_MOTORS_POWER_INSPECTOR) {
                opMode.setSelectedMotor(CalibrationOpMode.MotorTarget.DRIVE_STICK_LIVE);
            }
            long beforeBytes = (Long) getAllocBytes.invoke(threadMx, tidArgs);
            for (int i = ZERO; i < CAL_MEASURED_TICKS_PER_PAGE; i++) {
                opMode.tickLoop(CAL_HOT_LOOP_DT_SEC);
            }
            long afterBytes = (Long) getAllocBytes.invoke(threadMx, tidArgs);
            totalAllocatedBytes += (afterBytes - beforeBytes) - invokeBoxingOverheadBytes;
        }
        opMode.stopMatch();

        assertEquals(
                "Steady-state CalibrationOpMode.tickLoop + emitTelemetry allocated bytes across all 4 pages",
                ZERO_ALLOCATED_BYTES,
                totalAllocatedBytes);
    }

    @Test
    public void verifyZeroMagicNumbersInTeamCodeMainAndStrictFtcLibBoundary() throws IOException {
        List<File> teamCodeMainFiles = new ArrayList<>();
        collectJavaFiles(resolveDirectory(TEAMCODE_MAIN_REL, LOCAL_MAIN_REL), teamCodeMainFiles);
        assertTrue(teamCodeMainFiles.size() > ZERO);

        for (int i = ZERO; i < teamCodeMainFiles.size(); i++) {
            File file = teamCodeMainFiles.get(i);
            String source = new String(Files.readAllBytes(file.toPath()), StandardCharsets.UTF_8);
            String withoutStrings = STRING_OR_CHAR_LITERAL_PATTERN.matcher(source).replaceAll("\"\"");
            String withoutConstants = STATIC_FINAL_DECL_PATTERN.matcher(withoutStrings).replaceAll(";");
            Matcher m = BARE_NUMBER_PATTERN.matcher(withoutConstants);
            assertFalse(
                    "Inline magic number found in " + file.getPath()
                            + (m.find() ? (" -> " + m.group()) : ""),
                    BARE_NUMBER_PATTERN.matcher(withoutConstants).find());
        }

        List<File> ftcLibFiles = new ArrayList<>();
        collectJavaFiles(resolveDirectory(FTCLIB_MAIN_REL, FTCLIB_LOCAL_MAIN_REL), ftcLibFiles);
        assertTrue(ftcLibFiles.size() > ZERO);

        for (int i = ZERO; i < ftcLibFiles.size(); i++) {
            File file = ftcLibFiles.get(i);
            String source = new String(Files.readAllBytes(file.toPath()), StandardCharsets.UTF_8);
            String lower = source.toLowerCase();
            for (int k = ZERO; k < FORBIDDEN_FTCLIB_SEASON_TOKENS.length; k++) {
                String token = FORBIDDEN_FTCLIB_SEASON_TOKENS[k];
                assertFalse(
                        file.getPath() + " must not contain BIOBUZZ token " + token,
                        lower.contains(token));
            }
            String normalizedPath = file.getPath().replace('\\', SLASH_CHAR);
            boolean inHardwarePkg = normalizedPath.contains(
                    SLASH_CHAR + FTCLIB_HARDWARE_SEGMENT + SLASH_CHAR);
            if (!inHardwarePkg) {
                for (int k = ZERO; k < FORBIDDEN_FTCLIB_SDK_TOKENS.length; k++) {
                    String sdkToken = FORBIDDEN_FTCLIB_SDK_TOKENS[k];
                    assertFalse(
                            file.getPath() + " must not import FTC SDK token " + sdkToken,
                            source.contains(sdkToken));
                }
            }
        }
    }

    private static String extractMethodBody(String source, String methodSignaturePrefix) {
        int sigIdx = source.indexOf(methodSignaturePrefix);
        assertTrue("Missing method " + methodSignaturePrefix, sigIdx != NOT_FOUND);
        int openBraceIdx = source.indexOf(OPEN_BRACE_CHAR, sigIdx);
        assertTrue("Missing opening brace for " + methodSignaturePrefix, openBraceIdx != NOT_FOUND);
        int depth = ZERO;
        for (int i = openBraceIdx; i < source.length(); i++) {
            char ch = source.charAt(i);
            if (ch == OPEN_BRACE_CHAR) {
                depth += ONE;
            } else if (ch == CLOSE_BRACE_CHAR) {
                depth -= ONE;
                if (depth == ZERO) {
                    return source.substring(openBraceIdx, i + ONE);
                }
            }
        }
        assertTrue("Unclosed brace for " + methodSignaturePrefix, false);
        return source;
    }

    @Test
    public void verifyZeroTimersInAutoCommandsAndAutoOpModes() throws IOException {
        List<File> auditedFiles = new ArrayList<>();
        collectJavaFiles(resolveDirectory(COMMANDS_DIR_TEAMCODE_REL, COMMANDS_DIR_LOCAL_REL), auditedFiles);
        collectJavaFiles(resolveDirectory(AUTO_DIR_TEAMCODE_REL, AUTO_DIR_LOCAL_REL), auditedFiles);

        assertTrue(auditedFiles.size() > ZERO);

        for (int i = ZERO; i < auditedFiles.size(); i++) {
            File file = auditedFiles.get(i);
            String source = new String(Files.readAllBytes(file.toPath()), StandardCharsets.UTF_8);
            for (int j = ZERO; j < FORBIDDEN_TIMER_TOKENS.length; j++) {
                String token = FORBIDDEN_TIMER_TOKENS[j];
                assertFalse(
                        file.getName() + " must not use timer token " + token,
                        source.contains(token));
            }
        }
    }

    private static boolean isSubsystemClass(String className) {
        for (int i = ZERO; i < SUBSYSTEM_CLASS_NAMES.length; i++) {
            if (SUBSYSTEM_CLASS_NAMES[i].equals(className)) {
                return true;
            }
        }
        return false;
    }

    private static File resolveFile(String workspaceRelative, String moduleRelative) {
        File fromRoot = new File(workspaceRelative);
        if (fromRoot.isFile()) {
            return fromRoot;
        }
        return new File(moduleRelative);
    }

    private static File resolveDirectory(String workspaceRelative, String moduleRelative) {
        File fromRoot = new File(workspaceRelative);
        if (fromRoot.isDirectory()) {
            return fromRoot;
        }
        return new File(moduleRelative);
    }

    private static void collectJavaFiles(File dir, List<File> outFiles) {
        if (dir == null || !dir.isDirectory()) {
            return;
        }
        File[] children = dir.listFiles();
        if (children == null) {
            return;
        }
        for (int i = ZERO; i < children.length; i++) {
            File child = children[i];
            if (child.isDirectory()) {
                collectJavaFiles(child, outFiles);
            } else if (child.isFile() && child.getName().endsWith(JAVA_EXTENSION)) {
                outFiles.add(child);
            }
        }
    }
}
