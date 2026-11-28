package org.whitneyrobotics.ftc.teamcode.Extensions.GamepadEx;

import android.os.Build;

import androidx.annotation.RequiresApi;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.whitneyrobotics.ftc.teamcode.Libraries.JSON.RobotDataUtil;
import org.whitneyrobotics.ftc.teamcode.Libraries.JSON.WHSRobotData;

public class RumbleEffects {
    public static Gamepad.RumbleEffect endgame = new Gamepad.RumbleEffect.Builder()
            .addStep(1,1,500)
            .addStep(0,0,500)
            .addStep(1,1,500)
            .addStep(0,0,500)
            .addStep(1,1,1000)
            .build();

    public static Gamepad.RumbleEffect matchEnd = new Gamepad.RumbleEffect.Builder()
            .addStep(1,1,250)
            .addStep(0,0,250)
            .addStep(1,1,250)
            .addStep(0,0,250)
            .addStep(1,1,250)
            .addStep(0,0,250)
            .addStep(0.4,0.4,500)
            .addStep(0,0,500)
            .addStep(0.6,0.6,500)
            .addStep(0,0,500)
            .addStep(0.8,0.8,500)
            .addStep(0,0,500)
            .addStep(1,1,500)
            .addStep(0,0,500)
            .addStep(1,1,500)
            .addStep(0,0,500)
            .addStep(1,1,2000)
            .build();

    /** Length of one {@link #shotRange} pattern; resend it this often to keep it going. */
    public static final int SHOT_RANGE_PATTERN_MS = 500;

    /**
     * Hot/warm/cold "in shooting range" buzz. heat 1 = cold (short light tick), 2 = warm (half-on pulse),
     * 3 = hot (steady). strength scales everything, 0 to 1.
     */
    public static Gamepad.RumbleEffect shotRange(int heat, double strength) {
        Gamepad.RumbleEffect.Builder builder = new Gamepad.RumbleEffect.Builder();
        switch (heat) {
            case 3:
                // Slightly longer than the resend period so a steady buzz has no gaps.
                builder.addStep(strength, strength, SHOT_RANGE_PATTERN_MS + 100);
                break;
            case 2:
                builder.addStep(strength * 0.66, strength * 0.66, 250).addStep(0, 0, 250);
                break;
            default:
                builder.addStep(strength * 0.33, strength * 0.33, 120).addStep(0, 0, SHOT_RANGE_PATTERN_MS - 120);
                break;
        }
        return builder.build();
    }

    @RequiresApi(api = Build.VERSION_CODES.N)
    public void doStuff() {
        WHSRobotData.heading = 2;
        RobotDataUtil.load(WHSRobotData.class);
    }
}
