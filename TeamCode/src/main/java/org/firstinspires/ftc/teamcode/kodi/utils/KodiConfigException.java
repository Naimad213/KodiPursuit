package org.firstinspires.ftc.teamcode.kodi.utils;

import org.firstinspires.ftc.teamcode.kodi.builders.KodiBuilder;
import org.firstinspires.ftc.teamcode.kodi.interfaces.KodiPursuit;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/** Thrown by {@link KodiBuilder#build()} with <b>every</b> setup problem found, not just the first. */
public class KodiConfigException extends IllegalStateException {
    private final List<String> problems;

    public KodiConfigException(List<String> problems) {
        super(format(problems));
        this.problems = Collections.unmodifiableList(new ArrayList<>(problems));
    }

    public List<String> getProblems() {
        return problems;
    }

    private static String format(List<String> problems) {
        StringBuilder sb = new StringBuilder("KodiPursuit setup failed with ")
                .append(problems.size()).append(" problem(s):");
        for (String p : problems) sb.append("\n  - ").append(p);
        return sb.toString();
    }
}
