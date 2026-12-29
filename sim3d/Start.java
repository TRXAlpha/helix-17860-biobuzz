import javax.tools.*;
import java.io.*;
import java.net.*;
import java.nio.charset.StandardCharsets;
import java.nio.file.*;
import java.util.*;
import java.util.stream.*;

/**
 * Starts the 3D sim:   java sim3d/Start.java          (start.bat / start.sh do exactly this)
 * Compiles your real TeamCode with the FTC stand-ins (sim3d/src first, then sim/src) and runs it. No Gradle, no internet, no robot SDK.
 * --code COMMIT   drive with the TeamCode of an older commit, for example  --code d118c39  = TeleopLite build 18. Your files do not change (needs git).
 * An OpMode that needs something the sim does not have is left out, and the page says why.
 */
public class Start {
    public static void main(String[] a) throws Exception {
        Path home = home(a); JavaCompiler jc = ToolProvider.getSystemJavaCompiler();
        if (jc == null) { System.out.println("This Java has no compiler. Install a JDK 17 or newer, or Android Studio."); System.exit(1); }
        boolean browser = !Arrays.asList(a).contains("--no-browser"); int port = Integer.getInteger("port", 8017);
        Path team = home.getParent().resolve("TeamCode/src/main/java"); int ci = Arrays.asList(a).indexOf("--code"); if (ci >= 0 && ci + 1 < a.length) team = older(home, a[ci + 1]);
        while (true) {
            System.setProperty("sim3d.code", build(team, ci >= 0 && ci + 1 < a.length ? a[ci + 1] : "")); System.out.println(System.getProperty("sim3d.code"));
            Path out = home.resolve("out"); clean(out); Files.createDirectories(out); List<String> skipped = new ArrayList<>();
            System.out.println("Compiling TeamCode ..."); long t = System.nanoTime();
            if (!compile(jc, home, team, out, skipped)) { System.out.println("\nThe sim itself did not compile (see above)."); System.exit(1); }
            System.out.printf("Done in %.1f s.%s%n", (System.nanoTime() - t) / 1e9, skipped.isEmpty() ? "" : " Left out: " + skipped.size() + " files (the page lists them).");
            try (URLClassLoader cl = new URLClassLoader(new URL[]{out.toUri().toURL()}, Start.class.getClassLoader())) {
                Object again = cl.loadClass("sim3d.Main").getMethod("run", File.class, File.class, List.class, int.class, boolean.class).invoke(null, home.toFile(), out.toFile(), skipped, port, browser);
                if (!Boolean.TRUE.equals(again)) return;
            }
            browser = false;
        }
    }
    static Path home(String[] a) {
        for (String s : new String[]{System.getProperty("sim3d.home", "sim3d"), ".", "..", "../sim3d"}) { Path p = Paths.get(s).toAbsolutePath().normalize(); if (Files.exists(p.resolve("robot.properties")) && Files.exists(p.resolve("src/sim3d/Phys.java"))) return p; }
        System.out.println("Run this from the robot code folder (the one with TeamCode and sim3d)."); System.exit(1); return null;
    }
    /** Unpacks the TeamCode of an older commit into sim3d/out-code. */
    static Path older(Path home, String commit) throws Exception {
        if (!commit.matches("[A-Za-z0-9._/-]{1,80}") || commit.startsWith("-")) { System.out.println("Not a commit: " + commit); System.exit(1); }
        Path d = home.resolve("out-code"), zip = home.resolve("out-code.zip"); clean(d); Files.createDirectories(d);
        int e = new ProcessBuilder("git", "archive", "--format=zip", "-o", zip.toString(), commit, "TeamCode/src/main/java").directory(home.getParent().toFile()).inheritIO().start().waitFor();
        if (e != 0) { System.out.println("git does not know " + commit + ". Try: git fetch"); System.exit(1); }
        try (java.util.zip.ZipInputStream z = new java.util.zip.ZipInputStream(Files.newInputStream(zip))) { for (java.util.zip.ZipEntry q; (q = z.getNextEntry()) != null; ) { Path p = d.resolve(q.getName()).normalize(); if (q.isDirectory() || !p.startsWith(d)) continue; Files.createDirectories(p.getParent()); Files.copy(z, p); } }
        Files.delete(zip); return d.resolve("TeamCode/src/main/java");
    }
    static String build(Path team, String commit) {
        String b = ""; try { java.util.regex.Matcher m = java.util.regex.Pattern.compile("\"build (\\d+)").matcher(new String(Files.readAllBytes(team.resolve("org/firstinspires/ftc/teamcode/teleop/lite/TeleopLite.java")), StandardCharsets.UTF_8)); if (m.find()) b = "TeleopLite build " + m.group(1); } catch (IOException ignored) { }
        return commit.isEmpty() ? b : (b.isEmpty() ? "OLD CODE " : "OLD CODE: " + b + ", ") + "commit " + commit; }
    static void clean(Path d) throws IOException { if (Files.exists(d)) try (Stream<Path> s = Files.walk(d)) { for (Path p : s.sorted(Comparator.reverseOrder()).collect(Collectors.toList())) try { Files.delete(p); } catch (IOException ignored) { } } }
    static List<Path> java(Path d) throws IOException { if (!Files.exists(d)) return new ArrayList<>(); try (Stream<Path> s = Files.walk(d)) { return s.filter(p -> p.toString().endsWith(".java")).sorted().collect(Collectors.toList()); } }

    static boolean compile(JavaCompiler jc, Path home, Path team, Path out, List<String> skipped) throws IOException {
        Path repo = home.getParent(), s1 = home.resolve("src"), s2 = repo.resolve("sim/src");
        Map<String, Path> src = new TreeMap<>();                   // the first folder wins: sim3d replaces some of the 2D sim's files
        for (Path p : java(s1)) src.put(s1.relativize(p).toString(), p);
        for (Path p : java(s2)) { String r = s2.relativize(p).toString(); if (!r.startsWith("sim" + File.separator)) src.putIfAbsent(r, p); }
        for (Path p : java(team)) src.putIfAbsent(team.relativize(p).toString(), p);
        Set<Path> use = new LinkedHashSet<>(src.values()); Map<Path, String> why = new LinkedHashMap<>();
        for (int round = 0; round < 12; round++) {
            DiagnosticCollector<JavaFileObject> d = new DiagnosticCollector<>();
            try (StandardJavaFileManager fm = jc.getStandardFileManager(d, null, StandardCharsets.UTF_8)) {
                List<String> opt = new ArrayList<>(Arrays.asList("-d", out.toString(), "-nowarn", "-proc:none", "-Xmaxerrs", "2000", "-encoding", "UTF-8", "-implicit:none", "-sourcepath", ""));
                boolean ok = jc.getTask(null, fm, d, opt, null, fm.getJavaFileObjectsFromFiles(use.stream().map(Path::toFile).collect(Collectors.toList()))).call();
                if (ok) { for (Map.Entry<Path, String> e : why.entrySet()) skipped.add(e.getKey().getFileName() + ": " + e.getValue()); return true; }
            }
            Set<Path> bad = new LinkedHashSet<>();
            for (Diagnostic<? extends JavaFileObject> x : d.getDiagnostics()) if (x.getKind() == Diagnostic.Kind.ERROR && x.getSource() != null) {
                Path p = Paths.get(x.getSource().toUri()); String m = "line " + x.getLineNumber() + ": " + x.getMessage(Locale.ENGLISH).replaceAll("\\s+", " "); if (!p.startsWith(team)) { System.out.println(p + " " + m); return false; } bad.add(p); why.putIfAbsent(p, m); }
            if (bad.isEmpty()) { for (Diagnostic<?> x : d.getDiagnostics()) System.out.println(x); return false; }
            use.removeAll(bad);                                    // and again: files that used the left-out ones drop out next
        }
        return false;
    }
}
