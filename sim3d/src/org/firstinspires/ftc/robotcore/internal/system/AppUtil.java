package org.firstinspires.ftc.robotcore.internal.system;
import java.io.File;
public class AppUtil { public static final String ROOT_FOLDER = "out-logs"; static final AppUtil I = new AppUtil(); public static AppUtil getInstance() { return I; }
    public File getSettingsFile(String s) { return new File(sim3d.Sim.HOME, "settings/" + new File(s).getName()); } }
