package sim3d;

import com.qualcomm.robotcore.eventloop.opmode.*;
import sim.World;
import java.io.*;
import java.nio.*;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.*;

/** Real time: runs Sim at 1x with the wall clock, sends the picture 125 times a second, listens to the page. */
public class Main {
    static Web web; static double speed = 1; static boolean paused; static final Map<String, Class<?>> tele = new TreeMap<>(String.CASE_INSENSITIVE_ORDER), auto = new TreeMap<>(String.CASE_INSENSITIVE_ORDER);
    static final Map<String, String> pre = new HashMap<>(); static List<String> skipped = new ArrayList<>(); static String fitNote = ""; static boolean reload, fresh = true; static double bump; static String mode = "free", selT = "", selA = "";

    /** Returns true = compile again and start again (the RELOAD button). */
    public static boolean run(File home, File classes, List<String> notCompiled, int port, boolean browser) throws Exception {
        Sim.HOME = home; skipped = notCompiled; findOps(classes); P.load(new File(home, "robot.properties")); fitNote = DriveFit.auto(home); Sim.init();
        File[] old = new File(home, "out-logs/FIRST/lite_logs").listFiles(); if (old != null && old.length > 40) { Arrays.sort(old, Comparator.comparingLong(File::lastModified)); for (int i = 0; i < old.length - 40; i++) old[i].delete(); }   // match logs of the sim: keep 40
        for (int i = 0; ; i++) try { web = new Web(new File(home, "web"), port + i); port += i; break; } catch (java.net.BindException e) { if (i > 9) throw e; }
        web.fieldJson = field(); selT = tele.keySet().stream().filter(n -> n.toLowerCase().contains("lite") && n.toLowerCase().contains("red")).findFirst().orElse(tele.isEmpty() ? "" : tele.keySet().iterator().next());
        String url = "http://localhost:" + port + "/"; System.out.println("\n  HELIX 3D SIM is running:  " + url + "\n  Use Chrome or Edge. Close this window to stop the sim.\n");
        if (browser) openPage(url);
        Thread hi = new Thread(() -> { try { Thread.sleep(Long.MAX_VALUE); } catch (InterruptedException e) { } }); hi.setDaemon(true); hi.start();   // Windows: gives Thread.sleep a 1 ms clock
        long last = System.nanoTime(); double owe = 0, nextInfo = 0, late = 0;
        while (!reload) {
            for (String m; (m = web.in.poll()) != null; ) try { command(m); } catch (Exception e) { System.out.println("bad message " + m + ": " + e); }
            long now = System.nanoTime(); double dt = (now - last) / 1e9; last = now;
            if (paused || web.conns.isEmpty()) { owe = 0; if (web.conns.isEmpty()) World.pad.set(0, 0, 0, 0, 0, 0, 0); }
            else {
                owe += Math.min(dt, 0.1) * speed; int n = (int) (owe / Phys.DT); if (n > 60) { late++; n = 60; owe = 0; } else owe -= n * Phys.DT;    // a very slow PC: the sim runs slower, it does not jump
                for (int i = 0; i < n; i++) { Sim.tick(); bump = Math.max(bump, Sim.ph.bumps); Sim.ph.bumps = 0; if (Sim.doneT >= 0) { record(); Sim.doneT = -1; } }
            }
            web.state(state());
            double t = now / 1e9; if (t >= nextInfo || fresh) { nextInfo = t + 0.1; web.text(info(fresh)); fresh = false; }
            Thread.sleep(Math.max(1, 8 - (System.nanoTime() - now) / 1000000));
        }
        web.text("{\"reloading\":true}"); Thread.sleep(150); Sim.stopAll(); web.stop(); return true;
    }

    static void findOps(File dir) {
        List<File> f = new ArrayList<>(); walk(dir, f);
        for (File c : f) {
            String n = c.getPath().substring(dir.getPath().length() + 1).replace(File.separatorChar, '.').replaceAll("\\.class$", ""); if (!n.contains("teamcode") || n.contains("$")) continue;
            try {
                Class<?> k = Class.forName(n, false, Main.class.getClassLoader()); if (!OpMode.class.isAssignableFrom(k) || java.lang.reflect.Modifier.isAbstract(k.getModifiers()) || k.isAnnotationPresent(Disabled.class)) continue;
                TeleOp t = k.getAnnotation(TeleOp.class); Autonomous a = k.getAnnotation(Autonomous.class);
                if (t != null) tele.put(t.name().isEmpty() ? k.getSimpleName() : t.name(), k); if (a != null) { String s = a.name().isEmpty() ? k.getSimpleName() : a.name(); auto.put(s, k); pre.put(s, a.preselectTeleOp()); }
            } catch (Throwable e) { skipped.add(n.substring(n.lastIndexOf('.') + 1) + ": " + e); }
        }
    }
    static void walk(File d, List<File> o) { File[] l = d.listFiles(); if (l != null) for (File f : l) if (f.isDirectory()) walk(f, o); else if (f.getName().endsWith(".class")) o.add(f); }

    static void command(String m) throws Exception {
        String[] q = m.split("\t"); switch (q[0]) {
            case "p": double[] v = new double[8]; for (int i = 0; i < 7; i++) v[i] = Double.parseDouble(q[i + 1]); Sim.pad(v); break;
            case "hello": case "bye": fresh = true; break;
            case "play": mode = q[1]; selT = q[2]; selA = q[3]; Sim.blue = q[4].equals("blue"); Sim.spot = q[5].equals("far") ? 1 : 0; paused = false; Sim.play(mode, tele.get(selT), selT, auto.get(selA), selA); fresh = true; break;
            case "stop": Sim.stopAll(); break;
            case "side": if (Sim.op == null) { Sim.blue = q[1].equals("blue"); Sim.spot = q[2].equals("far") ? 1 : 0; Sim.phase = Sim.IDLE; Sim.resetField(); fresh = true; } break;
            case "pause": paused = q[1].equals("1"); break;
            case "speed": speed = Math.max(0.1, Math.min(1, Double.parseDouble(q[1]))); break;
            case "refill": Sim.refill(); break;
            case "nectar": Sim.nectar(); break;
            case "human": Sim.humanAuto = q[1].equals("1"); break;
            case "table": if (q[1].equals("1")) Sim.makeTable(); else Sim.noTable(); fresh = true; break;
            case "set": set(q[1], Double.parseDouble(q[2])); P.load(new File(Sim.HOME, "robot.properties")); Sim.stopAll(); Sim.slipStart(); Sim.ph.setup(); Sim.solveShot(); if (Sim.simTable()) Sim.makeTable(); Sim.phase = Sim.IDLE; Sim.resetField(); web.fieldJson = field(); fresh = true; web.text("{\"field\":true}"); break;
            case "reload": reload = true; break;
            default: }
    }
    /** Changes one number in robot.properties. The comments stay. */
    static void set(String k, double v) throws Exception {
        P.class.getField(k); if (Double.isNaN(v) || Double.isInfinite(v)) return; File f = new File(Sim.HOME, "robot.properties"); String s = new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8), n = v == Math.rint(v) && Math.abs(v) < 1e6 ? String.valueOf((long) v) : String.valueOf(v), r = s.replaceFirst("(?m)^" + k + "\\s*=.*$", k + " = " + n);
        if (r.equals(s) && !s.matches("(?s).*(?m)^" + k + "\\s*=.*")) r = s + "\n" + k + " = " + n + "\n"; Files.write(f.toPath(), r.getBytes(StandardCharsets.UTF_8)); }

    // ---- what the page gets ----
    static byte[] state() {
        Phys p = Sim.ph; ByteBuffer b = ByteBuffer.allocate(4 * (24 + p.balls.size() * 8)).order(ByteOrder.LITTLE_ENDIAN);
        double[] h = {World.t, Sim.phase, Sim.left(), p.phi[0], p.phi[1], p.rx, p.ry, p.rh, World.wrap(Sim.turretField() - p.rh), World.fly, Sim.angRoller, Sim.angFly, p.angL, p.angR, World.vbat, p.slip, bump, Sim.amps, Sim.mag.size(), Sim.op != null ? 1 : 0, Sim.phaseT0 - World.t, paused ? 1 : 0, Sim.tagsSeen, Math.hypot(p.vxAxle(), p.vyAxle())};
        bump = 0; for (double x : h) b.putFloat((float) x);
        for (Phys.Ball q : p.balls) if (q.state != Phys.HELD) { b.putFloat((float) q.x).putFloat((float) q.y).putFloat((float) q.z).putFloat((float) q.qx).putFloat((float) q.qy).putFloat((float) q.qz).putFloat((float) q.qw).putFloat(q.state); }
            else { double s = 0; for (Sim.Held e : Sim.mag) if (e.b == q) s = e.s; double[] w = inside(s); double c = Math.cos(p.rh), n = Math.sin(p.rh); b.putFloat((float) (p.rx + w[0] * c)).putFloat((float) (p.ry + w[0] * n)).putFloat((float) w[1]).putFloat(0).putFloat(0).putFloat(0).putFloat(1).putFloat(1); }
        return b.array();
    }
    /** Where a ball inside the robot is drawn: x ahead of the rear axle, height. */
    static double[] inside(double s) { double[][] k = {{-0.02, 0.27, 0.045}, {0.14, 0.12, 0.075}, {Sim.GATE, P.PIVOT_FWD, 0.19}, {Sim.WHEEL, P.PIVOT_FWD, 0.27}}; for (int i = 1; i < 4; i++) if (s <= k[i][0] || i == 3) { double u = Math.max(0, Math.min(1, (s - k[i - 1][0]) / (k[i][0] - k[i - 1][0]))); return new double[]{k[i - 1][1] + u * (k[i][1] - k[i - 1][1]), k[i - 1][2] + u * (k[i][2] - k[i - 1][2])}; } return new double[]{0, 0}; }

    static String info(boolean full) {
        List<Object> ev = new ArrayList<>(); synchronized (Sim.events) { for (double[] e : Sim.events) ev.add((int) e[0]); Sim.events.clear(); }
        int me = Sim.blue ? 1 : 0; double[] tips = new double[Sim.tipT.size()]; for (int i = 0; i < tips.length; i++) tips[i] = Sim.tipT.get(i);
        Map<String, Object> m = Web.map("tele", World.tele.shown, "op", Sim.opName, "error", Sim.error, "score", Sim.score(), "tips", Sim.ph.tips[me], "tipT", tips, "cell", Sim.ph.inCell(me), "up", Sim.ph.up[me], "shots", Sim.shots, "hits", Sim.hits, "picked", Sim.picked, "miss", new int[]{Sim.missShort, Sim.missLong, Sim.missSide, Sim.missOther, Sim.missOut}, "last", Sim.lastShot, "travel", Sim.travel, "loop", Sim.loopMs, "ev", ev);
        if (full) { Map<String, Object> r = new LinkedHashMap<>(); for (java.lang.reflect.Field f : P.class.getFields()) if (f.getType() == double.class) try { r.put(f.getName(), f.getDouble(null)); } catch (Exception ignored) { }
            m.putAll(Web.map("teleops", new ArrayList<>(tele.keySet()), "autos", new ArrayList<>(auto.keySet()), "pre", pre, "skipped", skipped, "robot", r, "shot", Sim.shotNote, "drive", Sim.ph.driveNote + (DriveFit.used(Sim.HOME) ? " (from your match log)" : " (not measured on your robot)"), "fit", fitNote.replace("\n", " \u00b7 "), "code", System.getProperty("sim3d.code", ""), "table", Sim.simTable(), "blue", Sim.blue, "far", Sim.spot == 1, "mode", mode, "selT", selT, "selA", selA, "human", Sim.humanAuto, "problem", P.problem + Sim.ph.driveBad, "runs", history())); }
        return Web.js(m);
    }
    static String field() {
        List<Object> l = new ArrayList<>(); for (Phys.Box b : Sim.ph.all) if (b.show) l.add(Web.map("n", b.name, "k", b.look, "f", b.frame, "c", new double[]{b.cx, b.cy, b.cz}, "h", new double[]{b.hx, b.hy, b.hz}, "u", b.u, "v", b.v, "w", b.w));
        List<Object> f = new ArrayList<>(); for (Phys.Flower q : Sim.ph.flowers) f.add(new double[]{q.x, q.y, q.yaw});
        return Web.js(Web.map("boxes", l, "flowers", f, "cell", new double[]{Phys.C_IN, Phys.C_OUT, Phys.C_HW, Phys.C_FLOOR, Phys.C_WALL, Phys.C_PEAK}, "pivot", new double[]{Phys.HIVE_X, Phys.PIVOT_Z}, "robot", new double[]{P.TRACK, P.WHEELBASE, P.WHEEL_D, P.ROLLER_X, P.ROLLER_Z, P.ROLLER_R, P.ROLLER_W, P.PIVOT_FWD, P.EXIT_H, P.CAM_H, P.CAM_PITCH, P.SHOT_ANGLE, P.LENGTH, P.WIDTH, P.REAR, P.EXIT_FWD}));
    }
    static void record() {
        int me = Sim.blue ? 1 : 0; int[] s = Sim.score(); File f = new File(Sim.HOME, "runs.csv"); boolean n = !f.exists();
        try (Writer w = new OutputStreamWriter(new FileOutputStream(f, true), StandardCharsets.UTF_8)) { if (n) w.write("date,mode,alliance,opmode,points,tips,shots,in_cell,balls_taken,meters\n");
            w.write(String.format(Locale.US, "%1$tF %1$tR,%2$s,%3$s,%4$s,%5$d,%6$d,%7$d,%8$d,%9$d,%10$.0f\n", new Date(), mode, Sim.blue ? "blue" : "red", selT.replace(',', ' '), s[0], Sim.ph.tips[me], Sim.shots, Sim.hits, Sim.picked, Sim.travel)); } catch (IOException e) { System.out.println("runs.csv: " + e); }
        fresh = true; }
    static List<Object> history() { List<Object> o = new ArrayList<>(); try { List<String> l = Files.readAllLines(new File(Sim.HOME, "runs.csv").toPath(), StandardCharsets.UTF_8); for (int i = Math.max(1, l.size() - 12); i < l.size(); i++) o.add(Arrays.asList(l.get(i).split(","))); } catch (IOException ignored) { } return o; }
    static void openPage(String url) { String os = System.getProperty("os.name").toLowerCase(); try { new ProcessBuilder(os.contains("win") ? new String[]{"rundll32", "url.dll,FileProtocolHandler", url} : os.contains("mac") ? new String[]{"open", url} : new String[]{"xdg-open", url}).start(); } catch (IOException ignored) { } }
}
