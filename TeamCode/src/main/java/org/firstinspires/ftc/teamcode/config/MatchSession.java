package org.firstinspires.ftc.teamcode.config;

import com.google.gson.Gson;
import com.google.gson.GsonBuilder;
import java.io.BufferedReader;
import java.io.BufferedWriter;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStreamReader;
import java.io.OutputStreamWriter;
import java.nio.charset.StandardCharsets;
import org.kodikas.ftclib.math.MathUtil;
import org.kodikas.ftclib.math.Pose2d;

public final class MatchSession {

    public static final String DEFAULT_SESSION_PATH = "/sdcard/config/match_state.json";
    private static final String TEMP_FILE_SUFFIX = ".tmp";
    private static final String BACKUP_FILE_SUFFIX = ".bak";
    private static final Gson GSON = new GsonBuilder().setPrettyPrinting().create();

    public static final class BeginningPose {

        public int poseNumber = FieldConfig.POSE_NUMBER_GARDEN;
        public double x = FieldConfig.RED_START_POSE_1_X_M;
        public double y = FieldConfig.RED_START_POSE_1_Y_M;
        public double headingRad = FieldConfig.RED_START_POSE_1_HEADING_RAD;
    }

    public static final class EndPose {

        public boolean hasEndPose = false;
        public double x = FieldConfig.RED_START_POSE_1_X_M;
        public double y = FieldConfig.RED_START_POSE_1_Y_M;
        public double headingRad = FieldConfig.RED_START_POSE_1_HEADING_RAD;
    }

    public static final class SessionData {

        public String alliance = FieldConfig.Alliance.RED.name();
        public BeginningPose beginningPose = new BeginningPose();
        public EndPose endPose = new EndPose();

        public FieldConfig.Alliance resolveAlliance() {
            if (alliance != null && FieldConfig.Alliance.BLUE.name().equalsIgnoreCase(alliance.trim())) {
                return FieldConfig.Alliance.BLUE;
            }
            return FieldConfig.Alliance.RED;
        }

        public int getPoseNumber() {
            if (beginningPose != null && beginningPose.poseNumber == FieldConfig.POSE_NUMBER_SCORING) {
                return FieldConfig.POSE_NUMBER_SCORING;
            }
            return FieldConfig.POSE_NUMBER_GARDEN;
        }

        public boolean hasAutoEndPose() {
            return endPose != null && endPose.hasEndPose;
        }

        public void sanitize() {
            FieldConfig.Alliance resolvedAlliance = resolveAlliance();
            alliance = resolvedAlliance.name();
            if (beginningPose == null) {
                beginningPose = new BeginningPose();
            }
            beginningPose.poseNumber = (beginningPose.poseNumber == FieldConfig.POSE_NUMBER_SCORING)
                    ? FieldConfig.POSE_NUMBER_SCORING
                    : FieldConfig.POSE_NUMBER_GARDEN;
            Pose2d canonicalStart = new Pose2d();
            FieldConfig.getStartingPoseInto(resolvedAlliance, beginningPose.poseNumber, canonicalStart);
            if (!Double.isFinite(beginningPose.x)
                    || !Double.isFinite(beginningPose.y)
                    || !Double.isFinite(beginningPose.headingRad)
                    || !FieldConfig.isInsideFieldBounds(beginningPose.x, beginningPose.y)) {
                beginningPose.x = canonicalStart.x;
                beginningPose.y = canonicalStart.y;
                beginningPose.headingRad = canonicalStart.heading;
            } else {
                beginningPose.headingRad = MathUtil.wrapAngleRad(beginningPose.headingRad);
            }

            if (endPose == null) {
                endPose = new EndPose();
            }
            if (!endPose.hasEndPose
                    || !Double.isFinite(endPose.x)
                    || !Double.isFinite(endPose.y)
                    || !Double.isFinite(endPose.headingRad)
                    || !FieldConfig.isInsideFieldBounds(endPose.x, endPose.y)) {
                endPose.hasEndPose = false;
                endPose.x = beginningPose.x;
                endPose.y = beginningPose.y;
                endPose.headingRad = beginningPose.headingRad;
            } else {
                endPose.headingRad = MathUtil.wrapAngleRad(endPose.headingRad);
            }
        }
    }

    private MatchSession() {
    }

    public static SessionData createForAllianceAndPose(
            FieldConfig.Alliance alliance,
            int poseNumber) {
        FieldConfig.Alliance resolvedAlliance = (alliance != null)
                ? alliance
                : FieldConfig.Alliance.RED;
        int resolvedPoseNumber = (poseNumber == FieldConfig.POSE_NUMBER_SCORING)
                ? FieldConfig.POSE_NUMBER_SCORING
                : FieldConfig.POSE_NUMBER_GARDEN;
        Pose2d startPose = new Pose2d();
        FieldConfig.getStartingPoseInto(resolvedAlliance, resolvedPoseNumber, startPose);
        SessionData data = new SessionData();
        data.alliance = resolvedAlliance.name();
        data.beginningPose.poseNumber = resolvedPoseNumber;
        data.beginningPose.x = startPose.x;
        data.beginningPose.y = startPose.y;
        data.beginningPose.headingRad = startPose.heading;
        data.endPose.hasEndPose = false;
        data.endPose.x = startPose.x;
        data.endPose.y = startPose.y;
        data.endPose.headingRad = startPose.heading;
        data.sanitize();
        return data;
    }

    public static SessionData loadDefault() {
        return loadFromFile(new File(DEFAULT_SESSION_PATH));
    }

    public static SessionData loadFromFile(File file) {
        SessionData fallback = createForAllianceAndPose(
                FieldConfig.Alliance.RED,
                FieldConfig.POSE_NUMBER_GARDEN);
        if (file == null || !file.exists() || !file.isFile()) {
            return fallback;
        }
        try (BufferedReader reader = new BufferedReader(
                new InputStreamReader(new FileInputStream(file), StandardCharsets.UTF_8))) {
            SessionData loaded = GSON.fromJson(reader, SessionData.class);
            if (loaded == null) {
                return fallback;
            }
            loaded.sanitize();
            return loaded;
        } catch (Exception ignored) {
            return fallback;
        }
    }

    public static boolean saveDefault(SessionData data) {
        return saveToFile(new File(DEFAULT_SESSION_PATH), data);
    }

    public static boolean saveToFile(File file, SessionData data) {
        if (file == null || data == null) {
            return false;
        }
        data.sanitize();
        File parent = file.getParentFile();
        if (parent != null && !parent.exists() && !parent.mkdirs()) {
            return false;
        }
        File tempFile = new File(parent, file.getName() + TEMP_FILE_SUFFIX);
        try (BufferedWriter writer = new BufferedWriter(
                new OutputStreamWriter(new FileOutputStream(tempFile), StandardCharsets.UTF_8))) {
            GSON.toJson(data, writer);
            writer.flush();
        } catch (IOException ignored) {
            if (tempFile.exists()) {
                tempFile.delete();
            }
            return false;
        }
        return replaceFileAtomically(tempFile, file);
    }

    public static boolean saveAutoEndPose(
            File file,
            FieldConfig.Alliance alliance,
            int poseNumber,
            Pose2d endPose) {
        if (endPose == null) {
            return false;
        }
        File targetFile = (file != null) ? file : new File(DEFAULT_SESSION_PATH);
        FieldConfig.Alliance resolvedAlliance = (alliance != null)
                ? alliance
                : FieldConfig.Alliance.RED;
        SessionData data = createForAllianceAndPose(resolvedAlliance, poseNumber);
        data.endPose.hasEndPose = true;
        data.endPose.x = endPose.x;
        data.endPose.y = endPose.y;
        data.endPose.headingRad = MathUtil.wrapAngleRad(endPose.heading);
        return saveToFile(targetFile, data);
    }

    public static void resolveInitialPoseInto(SessionData data, Pose2d outPose) {
        if (outPose == null) {
            return;
        }
        if (data != null
                && data.endPose != null
                && data.endPose.hasEndPose
                && Double.isFinite(data.endPose.x)
                && Double.isFinite(data.endPose.y)
                && Double.isFinite(data.endPose.headingRad)
                && FieldConfig.isInsideFieldBounds(data.endPose.x, data.endPose.y)) {
            outPose.set(data.endPose.x, data.endPose.y, MathUtil.wrapAngleRad(data.endPose.headingRad));
            return;
        }
        if (data != null
                && data.beginningPose != null
                && Double.isFinite(data.beginningPose.x)
                && Double.isFinite(data.beginningPose.y)
                && Double.isFinite(data.beginningPose.headingRad)
                && FieldConfig.isInsideFieldBounds(data.beginningPose.x, data.beginningPose.y)) {
            outPose.set(
                    data.beginningPose.x,
                    data.beginningPose.y,
                    MathUtil.wrapAngleRad(data.beginningPose.headingRad));
            return;
        }
        FieldConfig.Alliance resolvedAlliance = (data != null)
                ? data.resolveAlliance()
                : FieldConfig.Alliance.RED;
        int resolvedPoseNumber = (data != null)
                ? data.getPoseNumber()
                : FieldConfig.POSE_NUMBER_GARDEN;
        FieldConfig.getStartingPoseInto(resolvedAlliance, resolvedPoseNumber, outPose);
    }

    private static boolean replaceFileAtomically(File tempFile, File targetFile) {
        if (tempFile == null || targetFile == null || !tempFile.exists()) {
            return false;
        }
        if (tempFile.renameTo(targetFile)) {
            return true;
        }
        File backupFile = new File(targetFile.getParentFile(), targetFile.getName() + BACKUP_FILE_SUFFIX);
        if (backupFile.exists()) {
            backupFile.delete();
        }
        boolean backedUp = false;
        if (targetFile.exists()) {
            backedUp = targetFile.renameTo(backupFile);
            if (!backedUp) {
                targetFile.delete();
            }
        }
        boolean renamed = tempFile.renameTo(targetFile);
        if (renamed) {
            if (backupFile.exists()) {
                backupFile.delete();
            }
            return true;
        }
        if (backedUp && backupFile.exists()) {
            backupFile.renameTo(targetFile);
        }
        if (tempFile.exists()) {
            tempFile.delete();
        }
        return false;
    }
}
