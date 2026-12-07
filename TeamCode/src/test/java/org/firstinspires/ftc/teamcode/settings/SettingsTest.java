package org.firstinspires.ftc.teamcode.settings;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.TeamSettings;
import org.firstinspires.ftc.teamcode.auto.RoutineValidator;
import org.junit.Test;

public class SettingsTest {

    @Test
    public void defaultsMatchTheTeamRobot() {
        RobotDefaults defaults = new RobotDefaults() { };
        assertEquals(Kit.MECANUM, defaults.kit);
        assertEquals(1900, defaults.launcherTargetVelocity, 0);
        assertEquals(1800, defaults.launcherMinVelocity, 0);
        assertEquals(-1, defaults.intakeCollectPower, 0);
        assertEquals(-1, defaults.intakeFeedPower, 0);
        assertFalse(defaults.forwardPod1Reversed);
        assertTrue(defaults.routines().isEmpty());
    }

    @Test
    public void aTeamFileOverridesOnlyWhatItSets() {
        RobotDefaults team = new RobotDefaults() {
            {
                launcherTargetVelocity = 1700;
            }
        };
        RobotDefaults defaults = new RobotDefaults() { };
        assertEquals(1700, team.launcherTargetVelocity, 0);
        assertEquals(defaults.launcherMinVelocity, team.launcherMinVelocity, 0);
        assertEquals(defaults.driveSpeed, team.driveSpeed, 0);
    }

    @Test
    public void theShippedTeamSettingsAreValid() {
        TeamSettings settings = new TeamSettings();
        assertFalse(settings.routines().isEmpty());
        assertEquals(java.util.Collections.emptyList(),
                RoutineValidator.validateAll(settings.kit, settings.routines()));
    }
}
