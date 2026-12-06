package org.firstinspires.ftc.teamcode.tuning;

import org.firstinspires.ftc.teamcode.util.PursuitController;
import org.firstinspires.ftc.teamcode.util.PursuitParams;

import java.util.ArrayList;
import java.util.List;

/** Turns a finished run's {@link PathMetrics} into plain-language "change this" hints. Pure logic. */
public final class TuningAdvice {
    private TuningAdvice() {
    }

    public enum Kind {
        FORWARD,
        STRAFE,
        HEADING,
        PATH
    }

    public static List<String> advise(Kind kind, PursuitController.Status status, PathMetrics m, PursuitParams p) {
        List<String> out = new ArrayList<>();

        if (status == PursuitController.Status.TIMED_OUT) {
            out.add("TIMED OUT: the robot never arrived. Check motor directions (test 1) and that the pose axes "
                    + "match (test 2); otherwise the tolerance is too tight or the max speed too low.");
            return out;
        }
        if (status == PursuitController.Status.LOCALIZATION_LOST) {
            out.add("LOCALIZATION LOST: check the Pinpoint / odometry wiring and run the localization check (test 2).");
            return out;
        }
        if (status == PursuitController.Status.KILLED) {
            out.add("Stopped by you.");
            return out;
        }

        switch (kind) {
            case FORWARD:
            case STRAFE: {
                String v = kind == Kind.FORWARD ? "vV" : "hV";
                String br = kind == Kind.FORWARD ? "vBr" : "hBr";
                String a = kind == Kind.FORWARD ? "vA" : "hA";
                if (m.getMaxOvershootMm() > Math.max(1.5 * p.toleranceXY, 0.03 * m.getLengthMm())) {
                    out.add(String.format("Overshot by %.0f mm: raise %s (brake earlier) or lower %s.",
                            m.getMaxOvershootMm(), br, v));
                }
                if (m.getMaxCrossTrackMm() > Math.max(2 * p.toleranceXY, 0.08 * m.getLengthMm())) {
                    out.add(String.format("Drifted %.0f mm sideways: raise targetT, or check the strafe/forward "
                            + "wheel balance and the pose axes (test 2).", m.getMaxCrossTrackMm()));
                }
                if (m.getDurationSec() > 4.0 + m.getLengthMm() / 500.0) {
                    out.add(String.format("Slow (%.1f s): raise %s or %s.", m.getDurationSec(), v, a));
                }
                break;
            }
            case HEADING:
                if (m.getMaxHeadingOvershootDeg() > Math.max(2 * p.toleranceR, 5)) {
                    out.add(String.format("Overshot the turn by %.1f deg: raise rBr or lower rV.",
                            m.getMaxHeadingOvershootDeg()));
                }
                if (m.getDurationSec() > 3.0) {
                    out.add(String.format("Slow turn (%.1f s): raise rV or rA.", m.getDurationSec()));
                }
                break;
            case PATH:
                if (m.getMaxOvershootMm() > 2 * p.toleranceXY) {
                    out.add(String.format("Overshot by %.0f mm at the end: raise hBr/vBr or lower hV/vV.",
                            m.getMaxOvershootMm()));
                }
                out.add("Corners too wide? Lower targetR. Wobbling along the line? Raise targetR or lower targetT.");
                break;
        }

        if (out.isEmpty()) out.add("Looks good - no change needed.");
        return out;
    }
}
