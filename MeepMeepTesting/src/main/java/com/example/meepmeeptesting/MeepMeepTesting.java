package com.example.meepmeeptesting;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.VelConstraint;
import com.noahbres.meepmeep.MeepMeep;
import com.noahbres.meepmeep.core.colorscheme.scheme.ColorSchemeBlueDark;
import com.noahbres.meepmeep.roadrunner.DefaultBotBuilder;
import com.noahbres.meepmeep.roadrunner.entity.RoadRunnerBotEntity;

import java.awt.Image;
import java.io.IOException;
import java.io.InputStream;
import javax.imageio.ImageIO;

public class MeepMeepTesting {
    private static final String BIOBUZZ_FIELD_RESOURCE =
            "/background/season-2026-biobuzz/field-2026-juice-dark.png";

    // Mirrors BlueAuto.java 1-to-1 on the 2026-27 BIOBUZZ field:
    // Starts directly in front of the Blue Hive (0, +14), drives straight UNDER the Hive
    // through the 30.6"-tall A-frame tunnel, intakes/shoots Flower 1, stores Flower 2, and parks.
    private static final Pose2d START_POSE = new Pose2d(-63.0, 14.0, Math.toRadians(0.0));
    private static final Vector2d STRAFE_RIGHT_POS = new Vector2d(-63.0, 11.5);
    private static final Vector2d UNDER_HIVE_EXIT_POS = new Vector2d(36.0, 11.5);
    private static final Vector2d FLOWER1_APPROACH_POS = new Vector2d(44.0, 24.0);
    private static final Vector2d FLOWER1_INTAKE_POS = new Vector2d(59.0, 24.0); // Audience Wall Flower (+72, +24)
    private static final Vector2d CLEAR_HIVE_RETURN_POS = new Vector2d(44.0, 44.0);
    private static final Vector2d FLOWER2_APPROACH_POS = new Vector2d(-24.0, 46.0);
    private static final Vector2d FLOWER2_INTAKE_POS = new Vector2d(-24.0, 59.0); // Blue Wall Flower (-24, +72)
    private static final Vector2d FLOWER2_BACKOUT_POS = new Vector2d(-24.0, 50.0);
    private static final Vector2d BLUE_PARK_POS = new Vector2d(36.0, 57.0); // Blue Loading Zone

    private static final double FLOWER_INTAKE_MAX_VEL_IN_PER_SEC = 22.0;

    // Realistic shooting, servo deploy, and intake wait timings (exact match with BlueAuto.java)
    private static final double PRELOAD_SPINUP_SEC = 1.0;
    private static final double PRELOAD_SHOOT_SEC = 2.6;
    private static final double FLOWER_INTAKE_DEPLOY_SEC = 0.6;
    private static final double FLOWER1_INTAKE_SHOOT_SEC = 3.2;
    private static final double FLOWER2_INTAKE_STORE_SEC = 2.0;
    private static final double FLOWER_INTAKE_RETRACT_SEC = 0.3;

    public static void main(String[] args) {
        MeepMeep meepMeep = new MeepMeep(800);

        RoadRunnerBotEntity myBot = new DefaultBotBuilder(meepMeep)
                .setDimensions(18.0, 18.0)
                .setStartPose(START_POSE)
                // Matches MecanumDrive.PARAMS: maxVel, maxAccel, maxAngVel, maxAngAccel, trackWidth
                .setConstraints(50.0, 50.0, Math.PI, Math.PI, 15.0)
                .setColorScheme(new ColorSchemeBlueDark())
                .build();

        VelConstraint flowerIntakeVel = new TranslationalVelConstraint(FLOWER_INTAKE_MAX_VEL_IN_PER_SEC);

        myBot.runAction(myBot.getDrive().actionBuilder(START_POSE)
                // STEP 1: Spin up shooter & shoot all 4 pre-loaded Pollen directly in front of Hive
                .waitSeconds(PRELOAD_SPINUP_SEC)
                .waitSeconds(PRELOAD_SHOOT_SEC)

                // STEP 2: Strafe right slightly, drive STRAIGHT UNDER Hive, align with Audience Wall Flower
                .strafeToConstantHeading(STRAFE_RIGHT_POS)
                .strafeToConstantHeading(UNDER_HIVE_EXIT_POS)
                .strafeToConstantHeading(FLOWER1_APPROACH_POS)

                // Lower flower intake & align turret, drive slowly into Flower 1 & shoot all 4 balls
                .waitSeconds(FLOWER_INTAKE_DEPLOY_SEC)
                .strafeToConstantHeading(FLOWER1_INTAKE_POS, flowerIntakeVel)
                .waitSeconds(FLOWER1_INTAKE_SHOOT_SEC)

                // STEP 3: Stop shooting; keep intake lowered & move to Blue Wall Flower to store 4 pollen
                .strafeToConstantHeading(FLOWER1_APPROACH_POS)
                .strafeToConstantHeading(CLEAR_HIVE_RETURN_POS)
                .strafeToLinearHeading(FLOWER2_APPROACH_POS, Math.toRadians(90.0))
                .strafeToConstantHeading(FLOWER2_INTAKE_POS, flowerIntakeVel)
                .waitSeconds(FLOWER2_INTAKE_STORE_SEC)

                // STEP 4: Back off Flower 2, retract intake, and park in Blue Loading Zone (LEAVE + AUTO PARK)
                .strafeToConstantHeading(FLOWER2_BACKOUT_POS)
                .waitSeconds(FLOWER_INTAKE_RETRACT_SEC)
                .strafeToConstantHeading(BLUE_PARK_POS)
                .build());

        Image bioBuzzField = loadFieldImage();

        meepMeep.setBackground(bioBuzzField)
                .setDarkMode(true)
                .setBackgroundAlpha(0.95f)
                .addEntity(myBot);
        meepMeep.refreshTheme();
        meepMeep.start();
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
