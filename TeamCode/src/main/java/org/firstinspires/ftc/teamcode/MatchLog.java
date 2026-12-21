package org.firstinspires.ftc.teamcode;

import android.os.Environment;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/*
 * MATCH LOG: one CSV row per loop, saved on the robot in FIRST/lite_logs/ (own folder: the SDK prunes old files in FIRST/matchlogs).
 * It logs RAW inputs (sticks, sensors) and RAW outputs (motor powers), not screen text:
 * the sim replays the inputs and compares its outputs, so everything on the screen can be rebuilt.
 *
 *   log = new MatchLog("teleop_lite_blue", "t,volts,...");   // start()
 *   log.row(now, volts, ...);                                // every loop, same order as the header
 *   log.close();                                             // stop()
 *
 * Get the logs on a laptop:  adb pull /sdcard/FIRST/lite_logs
 * Then in sim/:  ./fit.sh lite_logs/<file>.csv   (fits the sim to the robot, then replays the match)
 *
 * Never crashes the OpMode: a write error just turns the log off.
 */
public class MatchLog {
    /** Extra text for the first line (build, settings). Set before new MatchLog(). */
    public static String NOTE = "";

    public static boolean ON = true;
    private BufferedWriter w;
    private final StringBuilder sb = new StringBuilder(512);
    private long lastFlush = System.nanoTime();
    public final String file;

    public MatchLog(String name, String header) {
        String f = "";
        if (ON) try {
            File dir = new File(Environment.getExternalStorageDirectory(), "FIRST/lite_logs");   // = /sdcard/FIRST/lite_logs
            dir.mkdirs();
            File out = new File(dir, name + "_" + new SimpleDateFormat("MMdd_HHmmss", Locale.US).format(new Date()) + ".csv");
            w = new BufferedWriter(new FileWriter(out), 1 << 16);
            w.write("# " + name + (NOTE.isEmpty() ? "" : " " + NOTE) + "\n" + header + "\n");
            f = out.getPath();
        } catch (Exception e) { w = null; }
        file = f;
    }

    /** One row. Numbers are written with 4 decimals at most (short file, fast). */
    public void row(double... v) {
        if (w == null) return;
        sb.setLength(0);
        for (int i = 0; i < v.length; i++) {
            if (i > 0) sb.append(',');
            double r = Math.round(v[i] * 10000) / 10000.0;
            if (r == (long) r) sb.append((long) r); else sb.append(r);
        }
        sb.append('\n');
        try {
            w.write(sb.toString());
            if (System.nanoTime() - lastFlush > 2_000_000_000L) { w.flush(); lastFlush = System.nanoTime(); }  // lose 2 s max
        } catch (Exception e) { close(); }
    }

    public void close() {
        try { if (w != null) w.close(); } catch (Exception ignored) { }
        w = null;
    }
}
