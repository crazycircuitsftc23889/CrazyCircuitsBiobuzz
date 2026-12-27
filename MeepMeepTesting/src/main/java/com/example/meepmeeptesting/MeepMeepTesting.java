package com.example.meepmeeptesting;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.VelConstraint;
import com.noahbres.meepmeep.MeepMeep;
import com.noahbres.meepmeep.core.colorscheme.scheme.ColorSchemeBlueDark;
import com.noahbres.meepmeep.core.colorscheme.scheme.ColorSchemeRedDark;
import com.noahbres.meepmeep.roadrunner.DefaultBotBuilder;
import com.noahbres.meepmeep.roadrunner.entity.RoadRunnerBotEntity;

import java.awt.Image;
import java.io.IOException;
import java.io.InputStream;
import javax.imageio.ImageIO;

public class MeepMeepTesting {
    private static final String BIOBUZZ_FIELD_RESOURCE =
            "/background/season-2026-biobuzz/field-2026-juice-dark.png";

    private enum AutoMode {
        BLUE_AUTO,
        BLUE_AUTO_2,
        RED_AUTO,
        RED_AUTO_2,
        BOTH_AUTO_2
    }

    // Change this to preview any Auto path (defaults to BLUE_AUTO_2)
    private static final AutoMode SELECTED_MODE = AutoMode.BLUE_AUTO_2;

    private static final double FLOWER_INTAKE_MAX_VEL_IN_PER_SEC = 22.0;

    // Shared timings for BlueAuto / RedAuto
    private static final double PRELOAD_SPINUP_SEC = 1.0;
    private static final double AUTO1_PRELOAD_SHOOT_SEC = 2.6;
    private static final double FLOWER_INTAKE_DEPLOY_SEC = 0.6;
    private static final double AUTO1_FLOWER1_INTAKE_SHOOT_SEC = 3.2;
    private static final double AUTO1_FLOWER2_INTAKE_STORE_SEC = 2.0;
    private static final double FLOWER_INTAKE_RETRACT_SEC = 0.3;

    // Shared timings for BlueAuto2 / RedAuto2 (extra return + Hive-tipping shot before park)
    private static final double AUTO2_PRELOAD_SHOOT_SEC = 2.4;
    private static final double AUTO2_FLOWER1_INTAKE_SHOOT_SEC = 3.0;
    private static final double AUTO2_FLOWER2_INTAKE_STORE_SEC = 1.8;
    private static final double AUTO2_FLOWER2_SHOOT_SEC = 2.4;

    public static void main(String[] args) {
        MeepMeep meepMeep = new MeepMeep(800);
        Image bioBuzzField = loadFieldImage();

        meepMeep.setBackground(bioBuzzField)
                .setDarkMode(true)
                .setBackgroundAlpha(0.95f);

        switch (SELECTED_MODE) {
            case BLUE_AUTO:
                meepMeep.addEntity(buildBot(meepMeep, true, false));
                break;
            case BLUE_AUTO_2:
                meepMeep.addEntity(buildBot(meepMeep, true, true));
                break;
            case RED_AUTO:
                meepMeep.addEntity(buildBot(meepMeep, false, false));
                break;
            case RED_AUTO_2:
                meepMeep.addEntity(buildBot(meepMeep, false, true));
                break;
            case BOTH_AUTO_2:
                meepMeep.addEntity(buildBot(meepMeep, true, true));
                meepMeep.addEntity(buildBot(meepMeep, false, true));
                break;
        }

        meepMeep.refreshTheme();
        meepMeep.start();
    }

    private static RoadRunnerBotEntity buildBot(MeepMeep meepMeep, boolean isBlue, boolean isAuto2) {
        double ySign = isBlue ? 1.0 : -1.0;

        Pose2d startPose = new Pose2d(-63.0, 14.0 * ySign, Math.toRadians(0.0));
        Vector2d strafeAlignPos = new Vector2d(-63.0, 11.5 * ySign);
        Vector2d underHiveExitPos = new Vector2d(36.0, 11.5 * ySign);
        Vector2d flower1ApproachPos = new Vector2d(44.0, 24.0 * ySign);
        Vector2d flower1IntakePos = new Vector2d(59.0, 24.0 * ySign);
        Vector2d clearHiveReturnPos = new Vector2d(44.0, 44.0 * ySign);
        Vector2d flower2ApproachPos = new Vector2d(-24.0, 46.0 * ySign);
        Vector2d flower2IntakePos = new Vector2d(-24.0, 59.0 * ySign);
        Vector2d flower2BackoutPos = new Vector2d(-24.0, 50.0 * ySign);
        Vector2d flower2ShootPos = new Vector2d(59.0, 14.0 * ySign);
        Vector2d parkPos = new Vector2d(36.0, 57.0 * ySign);

        RoadRunnerBotEntity bot = new DefaultBotBuilder(meepMeep)
                .setDimensions(18.0, 18.0)
                .setStartPose(startPose)
                // Matches MecanumDrive.PARAMS: maxVel, maxAccel, maxAngVel, maxAngAccel, trackWidth
                .setConstraints(50.0, 50.0, Math.PI, Math.PI, 15.0)
                .setColorScheme(isBlue ? new ColorSchemeBlueDark() : new ColorSchemeRedDark())
                .build();

        VelConstraint flowerIntakeVel = new TranslationalVelConstraint(FLOWER_INTAKE_MAX_VEL_IN_PER_SEC);
        double flower2HeadingRad = Math.toRadians(90.0 * ySign);

        if (isAuto2) {
            // Mirrors BlueAuto2.java / RedAuto2.java 1-to-1
            bot.runAction(bot.getDrive().actionBuilder(startPose)
                    // STEP 1: Spin up & shoot 4 pre-loaded pollen directly in front of Hive
                    .waitSeconds(PRELOAD_SPINUP_SEC)
                    .waitSeconds(AUTO2_PRELOAD_SHOOT_SEC)

                    // STEP 2: Drive UNDER Hive to Audience Wall Flower & shoot all 4 balls
                    .strafeToConstantHeading(strafeAlignPos)
                    .strafeToConstantHeading(underHiveExitPos)
                    .strafeToConstantHeading(flower1ApproachPos)
                    .waitSeconds(FLOWER_INTAKE_DEPLOY_SEC)
                    .strafeToConstantHeading(flower1IntakePos, flowerIntakeVel)
                    .waitSeconds(AUTO2_FLOWER1_INTAKE_SHOOT_SEC)

                    // STEP 3: Drive to Alliance Wall Flower (Flower 2) & store 4 balls
                    .strafeToConstantHeading(flower1ApproachPos)
                    .strafeToConstantHeading(clearHiveReturnPos)
                    .strafeToLinearHeading(flower2ApproachPos, flower2HeadingRad)
                    .strafeToConstantHeading(flower2IntakePos, flowerIntakeVel)
                    .waitSeconds(AUTO2_FLOWER2_INTAKE_STORE_SEC)

                    // STEP 4: Drive to opposite (+X) side of Hive & shoot 4 balls to tip it
                    .strafeToConstantHeading(flower2BackoutPos)
                    .strafeToLinearHeading(clearHiveReturnPos, Math.toRadians(180.0))
                    .strafeToConstantHeading(flower2ShootPos)
                    .waitSeconds(AUTO2_FLOWER2_SHOOT_SEC)

                    // STEP 5: Park in Loading Zone (stays clear of Hive at x >= 36)
                    .strafeToConstantHeading(parkPos)
                    .build());
        } else {
            // Mirrors BlueAuto.java / RedAuto.java 1-to-1
            bot.runAction(bot.getDrive().actionBuilder(startPose)
                    // STEP 1: Spin up & shoot 4 pre-loaded pollen directly in front of Hive
                    .waitSeconds(PRELOAD_SPINUP_SEC)
                    .waitSeconds(AUTO1_PRELOAD_SHOOT_SEC)

                    // STEP 2: Drive UNDER Hive to Audience Wall Flower & shoot all 4 balls
                    .strafeToConstantHeading(strafeAlignPos)
                    .strafeToConstantHeading(underHiveExitPos)
                    .strafeToConstantHeading(flower1ApproachPos)
                    .waitSeconds(FLOWER_INTAKE_DEPLOY_SEC)
                    .strafeToConstantHeading(flower1IntakePos, flowerIntakeVel)
                    .waitSeconds(AUTO1_FLOWER1_INTAKE_SHOOT_SEC)

                    // STEP 3: Drive to Alliance Wall Flower (Flower 2) & store 4 balls
                    .strafeToConstantHeading(flower1ApproachPos)
                    .strafeToConstantHeading(clearHiveReturnPos)
                    .strafeToLinearHeading(flower2ApproachPos, flower2HeadingRad)
                    .strafeToConstantHeading(flower2IntakePos, flowerIntakeVel)
                    .waitSeconds(AUTO1_FLOWER2_INTAKE_STORE_SEC)

                    // STEP 4: Back off Flower 2, retract intake, and park in Loading Zone
                    .strafeToConstantHeading(flower2BackoutPos)
                    .waitSeconds(FLOWER_INTAKE_RETRACT_SEC)
                    .strafeToConstantHeading(parkPos)
                    .build());
        }

        return bot;
    }

    private static Image loadFieldImage() {
        try (InputStream stream = MeepMeepTesting.class.getResourceAsStream(BIOBUZZ_FIELD_RESOURCE)) {
            if (stream == null) {
                throw new IllegalStateException("Field image resource not found: " + BIOBUZZ_FIELD_RESOURCE);
            }
            Image image = ImageIO.read(stream);
            if (image == null) {
                throw new IllegalStateException("Failed to decode field image: " + BIOBUZZ_FIELD_RESOURCE);
            }
            return image;
        } catch (IOException e) {
            throw new RuntimeException("Failed to load field image: " + BIOBUZZ_FIELD_RESOURCE, e);
        }
    }
}
