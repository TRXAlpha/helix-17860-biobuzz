package com.qualcomm.robotcore.util;
import java.io.*; import java.nio.charset.StandardCharsets; import java.nio.file.*;
/** Real files here: sim3d/settings = the robot's /sdcard/FIRST/settings (robot_calib.txt, shot_table.csv, turret_trim.txt ...). */
public class ReadWriteFile {
    public static void writeFile(File f, String s) { try { if (f.getParentFile() != null) f.getParentFile().mkdirs(); Files.write(f.toPath(), s.getBytes(StandardCharsets.UTF_8)); } catch (IOException e) { throw new RuntimeException(e); } }
    public static String readFile(File f) { try { return new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8); } catch (IOException e) { throw new RuntimeException(e); } }
}
