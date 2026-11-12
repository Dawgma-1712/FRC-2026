package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.commandFactories.PathToPose;

import java.util.ArrayList;
import java.util.List;

public class ModularAutoHandler {

    private static final String NONE = "None";

    // allow driver to choose which actions the auto will take
    // these hold auto names, not PathPlannerAutos, so a fresh command gets built every time auto runs
    public SendableChooser<String> startingSide;
    public SendableChooser<String> action1;
    public SendableChooser<String> action2;
    public SendableChooser<String> action3;

    // draws the selected autos on the dashboard so drivers can check them before the match
    private final Field2d previewField = new Field2d();
    private String lastPreviewKey = "";

    public ModularAutoHandler() {

        // this all just sends dropdown menus to select autos from to our driver dashboard

        startingSide = new SendableChooser<String>();
        startingSide.setDefaultOption("Left", "Left");
        startingSide.addOption("Mid", "Mid");
        startingSide.addOption("Right", "Right");

        SmartDashboard.putData("Starting Side", startingSide);

        action1 = createActionChooser();
        SmartDashboard.putData("Action 1", action1);

        action2 = createActionChooser();
        SmartDashboard.putData("Action 2", action2);

        action3 = createActionChooser();
        SmartDashboard.putData("Action 3", action3);

        SmartDashboard.putData("Modular Auto Preview", previewField);

    }

    private SendableChooser<String> createActionChooser() {
        SendableChooser<String> chooser = new SendableChooser<String>();
        // default to doing nothing so getSelected() never returns null
        chooser.setDefaultOption("None", NONE);
        chooser.addOption("Gather Depot", "Gather Depot");
        chooser.addOption("Gather Human", "Gather Human");
        // chooser.addOption("Gather Neutral", "Gather Neutral");
        chooser.addOption("Shoot Q1", "S1");
        chooser.addOption("Shoot Q2", "S2");
        chooser.addOption("Shoot Q3", "S3");
        chooser.addOption("Shoot Q4", "S4");
        return chooser;
    }

    // called when auto starts (autonomousInit)
    public Command getSelectedModularCommand() {

        System.out.println(String.join("-", startingSide.getSelected(), action1.getSelected(), action2.getSelected(), action3.getSelected()));

        // runs the selected autos one after another
        // everything is built new on each call because a command can only be in one group,
        // reusing the same PathPlannerAuto would throw the second time auto is enabled
        return new SequentialCommandGroup(

            new PathPlannerAuto(startingSide.getSelected()),
            pathToThenRun(action1.getSelected()),
            pathToThenRun(action2.getSelected()),
            pathToThenRun(action3.getSelected())

        );

    }

    // drives to the start of the chosen auto, then runs it
    private Command pathToThenRun(String autoName) {
        if (autoName == null || autoName.equals(NONE)) {
            return Commands.none();
        }

        PathPlannerAuto auto = new PathPlannerAuto(autoName);
        return new SequentialCommandGroup(
            PathToPose.pathToPose(auto.getStartingPose()),
            auto
        );
    }

    // call periodically while disabled, it only redraws when a selection or the alliance changes
    public void updatePreview() {
        boolean flip = AutoBuilder.shouldFlip();
        String[] autoNames = { startingSide.getSelected(), action1.getSelected(), action2.getSelected(), action3.getSelected() };

        String key = String.join("-", autoNames) + "-" + flip;
        if (key.equals(lastPreviewKey)) {
            return;
        }
        lastPreviewKey = key;

        Pose2d previousEnd = null;
        for (int i = 0; i < autoNames.length; i++) {
            List<Pose2d> autoPoses = getAutoPoses(autoNames[i], flip);
            previewField.getObject(i == 0 ? "Starting Side" : "Action " + i).setPoses(autoPoses);

            if (i == 0 && !autoPoses.isEmpty()) {
                previewField.setRobotPose(autoPoses.get(0));
            }

            if (i > 0) {
                // the real pathfind route is made while auto runs, so this is only a straight line between the autos
                List<Pose2d> pathfindPoses = new ArrayList<>();
                if (previousEnd != null && !autoPoses.isEmpty()) {
                    // lots of points so Elastic draws it as a line instead of robot outlines
                    for (int step = 0; step <= 20; step++) {
                        pathfindPoses.add(previousEnd.interpolate(autoPoses.get(0), step / 20.0));
                    }
                }
                previewField.getObject("Pathfind " + i).setPoses(pathfindPoses);
            }

            if (!autoPoses.isEmpty()) {
                previousEnd = autoPoses.get(autoPoses.size() - 1);
            }
        }
    }

    // every point along the auto's paths, flipped to the red side if needed
    private List<Pose2d> getAutoPoses(String autoName, boolean flip) {
        List<Pose2d> poses = new ArrayList<>();
        if (autoName == null || autoName.equals(NONE)) {
            return poses;
        }

        try {
            for (PathPlannerPath path : PathPlannerAuto.getPathGroupFromAutoFile(autoName)) {
                poses.addAll((flip ? path.flipPath() : path).getPathPoses());
            }
        } catch (Exception e) {
            DriverStation.reportWarning("Couldn't draw preview for auto " + autoName + ": " + e.getMessage(), false);
        }
        return poses;
    }

}
