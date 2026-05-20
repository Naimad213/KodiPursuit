package org.firstinspires.ftc.teamcode.interfaces;



public interface KodiPursuit {

    void goTo(double x, double y);

    void goTo(double x, double y, double theta);

    void execute();



    void printTelemetry();

    boolean finished();

    void kill();
}
