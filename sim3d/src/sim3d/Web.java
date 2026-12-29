package sim3d;

import java.io.*;
import java.net.*;
import java.nio.*;
import java.nio.charset.StandardCharsets;
import java.security.MessageDigest;
import java.util.*;
import java.util.concurrent.*;

/** A very small web server: the page (web/) + one WebSocket. Only this computer can reach it (127.0.0.1). */
class Web {
    final ServerSocket ss; final File root; final BlockingQueue<String> in = new LinkedBlockingQueue<>(); final List<Conn> conns = new CopyOnWriteArrayList<>(); volatile String fieldJson = "{}"; volatile boolean open = true;
    Web(File root, int port) throws IOException {
        this.root = root; ss = new ServerSocket(); ss.setReuseAddress(true); ss.bind(new InetSocketAddress(InetAddress.getByName("127.0.0.1"), port), 20);
        thread(() -> { while (open) try { Socket s = ss.accept(); thread(() -> { try { serve(s); } catch (Exception e) { close(s); } }); } catch (IOException e) { } });
    }
    static void thread(Runnable r) { Thread t = new Thread(r, "web"); t.setDaemon(true); t.start(); }
    static void close(Closeable c) { try { c.close(); } catch (IOException ignored) { } }
    void stop() { open = false; close(ss); for (Conn c : conns) close(c.s); }

    static String line(InputStream i) throws IOException { StringBuilder b = new StringBuilder(); for (int c; (c = i.read()) >= 0 && c != '\n'; ) if (c != '\r') { b.append((char) c); if (b.length() > 8000) throw new IOException("long"); } return b.toString(); }
    void serve(Socket s) throws Exception {
        s.setTcpNoDelay(true); InputStream i = new BufferedInputStream(s.getInputStream()); OutputStream o = new BufferedOutputStream(s.getOutputStream());
        String[] q = line(i).split(" "); Map<String, String> h = new HashMap<>(); for (String l; !(l = line(i)).isEmpty() && h.size() < 60; ) { int k = l.indexOf(':'); if (k > 0) h.put(l.substring(0, k).trim().toLowerCase(Locale.ROOT), l.substring(k + 1).trim()); }
        String host = h.getOrDefault("host", ""), or = h.get("origin"); int p = ss.getLocalPort(); boolean mine = host.equals("localhost:" + p) || host.equals("127.0.0.1:" + p);
        if (q.length < 2 || !q[0].equals("GET") || !mine || or != null && !or.equals("http://" + host)) { send(o, "403 Forbidden", "text/plain", "no".getBytes()); s.close(); return; }   // other web pages must not drive the sim
        String path = q[1].split("\\?")[0];
        if (path.equals("/ws") && h.containsKey("sec-websocket-key")) {
            String k = Base64.getEncoder().encodeToString(MessageDigest.getInstance("SHA-1").digest((h.get("sec-websocket-key") + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").getBytes(StandardCharsets.US_ASCII)));
            o.write(("HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: " + k + "\r\n\r\n").getBytes(StandardCharsets.US_ASCII)); o.flush();
            Conn c = new Conn(s, o); conns.add(c); thread(c::writer); in.add("hello"); try { c.reader(i); } finally { conns.remove(c); c.dead = true; synchronized (c) { c.notifyAll(); } close(s); in.add("bye"); } return;
        }
        if (path.equals("/field.json")) send(o, "200 OK", "application/json", fieldJson.getBytes(StandardCharsets.UTF_8));
        else {
            String n = path.equals("/") ? "index.html" : path.substring(1); File f = new File(root, n);
            if (!n.matches("[A-Za-z0-9._-]+") || !f.isFile()) send(o, "404 Not Found", "text/plain", "not found".getBytes());
            else send(o, "200 OK", n.endsWith(".html") ? "text/html; charset=utf-8" : n.endsWith(".js") ? "text/javascript; charset=utf-8" : "application/octet-stream", java.nio.file.Files.readAllBytes(f.toPath()));
        }
        s.close();
    }
    static void send(OutputStream o, String st, String type, byte[] b) throws IOException { o.write(("HTTP/1.1 " + st + "\r\nContent-Type: " + type + "\r\nContent-Length: " + b.length + "\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n").getBytes(StandardCharsets.US_ASCII)); o.write(b); o.flush(); }

    class Conn {
        final Socket s; final OutputStream o; byte[] state; final Deque<byte[]> text = new ArrayDeque<>(); volatile boolean dead;
        Conn(Socket s, OutputStream o) { this.s = s; this.o = o; }
        void reader(InputStream i) throws IOException {
            DataInputStream d = new DataInputStream(i);
            while (true) {
                int a = d.readUnsignedByte(), b = d.readUnsignedByte(), op = a & 15; long n = b & 127; if (n == 126) n = d.readUnsignedShort(); else if (n == 127) n = d.readLong();
                if (n > 4000 || (b & 128) == 0) return; byte[] m = new byte[4], p = new byte[(int) n]; d.readFully(m); d.readFully(p); for (int k = 0; k < p.length; k++) p[k] ^= m[k & 3];
                if (op == 8) return; if (op == 1) in.add(new String(p, StandardCharsets.UTF_8));
            }
        }
        /** Only the newest state is sent. A slow browser never slows the physics. */
        void writer() {
            try { while (!dead) { byte[] st, tx; synchronized (this) { while (state == null && text.isEmpty() && !dead) wait(500); st = state; state = null; tx = text.poll(); } if (tx != null) frame(1, tx); if (st != null) frame(2, st); o.flush(); } } catch (Exception e) { dead = true; close(s); }
        }
        void frame(int op, byte[] b) throws IOException { o.write(128 | op); if (b.length < 126) o.write(b.length); else if (b.length < 65536) { o.write(126); o.write(b.length >> 8); o.write(b.length); } else { o.write(127); for (int k = 7; k >= 0; k--) o.write(k > 3 ? 0 : b.length >> (8 * k)); } o.write(b); }
    }
    void state(byte[] b) { for (Conn c : conns) synchronized (c) { c.state = b; c.notify(); } }
    void text(String t) { byte[] b = t.getBytes(StandardCharsets.UTF_8); for (Conn c : conns) synchronized (c) { if (c.text.size() < 50) c.text.add(b); c.notify(); } }

    // ---- a little JSON ----
    static String js(Object v) {
        if (v == null) return "null"; if (v instanceof Boolean || v instanceof Integer || v instanceof Long) return v.toString(); if (v instanceof Double) { double d = (Double) v; return Double.isNaN(d) || Double.isInfinite(d) ? "null" : String.format(Locale.US, "%.5g", d).contains("e") ? String.valueOf(d) : String.format(Locale.US, "%.4f", d); }
        if (v instanceof double[]) { List<Object> l = new ArrayList<>(); for (double x : (double[]) v) l.add(x); return js(l); } if (v instanceof int[]) { List<Object> l = new ArrayList<>(); for (int x : (int[]) v) l.add(x); return js(l); }
        if (v instanceof Map) { StringBuilder b = new StringBuilder("{"); for (Map.Entry<?, ?> e : ((Map<?, ?>) v).entrySet()) b.append(b.length() > 1 ? "," : "").append(js(e.getKey().toString())).append(':').append(js(e.getValue())); return b.append('}').toString(); }
        if (v instanceof Iterable) { StringBuilder b = new StringBuilder("["); for (Object x : (Iterable<?>) v) b.append(b.length() > 1 ? "," : "").append(js(x)); return b.append(']').toString(); }
        StringBuilder b = new StringBuilder("\""); for (char c : v.toString().toCharArray()) if (c == '"' || c == '\\') b.append('\\').append(c); else if (c < 32) b.append(String.format("\\u%04x", (int) c)); else b.append(c); return b.append('"').toString();
    }
    static Map<String, Object> map(Object... kv) { Map<String, Object> m = new LinkedHashMap<>(); for (int i = 0; i < kv.length; i += 2) m.put((String) kv[i], kv[i + 1]); return m; }
}
