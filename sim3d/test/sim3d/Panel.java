package sim3d;

import java.util.*;

/**
 * Where BOUNCE_CELL_CM comes from: a POLLEN hits a skin of the CELL, worked out from the material. ./check.sh panel [bounce on something hard, cm]
 * Skins: PETG, 0.02 in = 0.51 mm thick (AndyMark am-5869, am-5870, am-5871), tied with cable ties every ~7 cm to the ribs (Assembly Guide step 6.7).
 * The skin is a net of masses with stretch and bending, it may bend far (a POLLEN at 4 m/s pushes it in by about 1 cm). The ball is a spring with a damper that alone gives the bounce on something hard.
 */
public class Panel {
    static final double E = 2.1e9, RHO = 1270, T = 0.000508, LOSS = 0.03, TIE = 2e5; static double PLAY = Double.parseDouble(System.getProperty("play", "0.001"));      // PETG data sheets: 2.0-2.2 GPa, 1.27 g/cm3. LOSS (part of the critical damping of the stretch) is a guess
    /** Speed after / speed before for a hit at (u, v) = part of the width and height, w x d metres. */
    static double rebound(double w, double d, double u, double v, double speed, double hardE, boolean[][] held, int nx, int ny) {
        double a = w / (nx - 1), b = d / (ny - 1), m = RHO * T * a * b, dt = 4e-6, D = E * T * T * T / (12 * (1 - 0.14)); int n = nx * ny; double[] x = new double[n], y = new double[n], z = new double[n], vx = new double[n], vy = new double[n], vz = new double[n], fx = new double[n], fy = new double[n], fz = new double[n], lap = new double[n];
        int[] p = new int[4 * n], q = new int[4 * n]; double[] len = new double[4 * n], k = new double[4 * n]; int s = 0;
        for (int j = 0; j < ny; j++) for (int i = 0; i < nx; i++) { int o = j * nx + i; x[o] = i * a; y[o] = j * b; int[][] nb = {{1, 0}, {0, 1}, {1, 1}, {-1, 1}}; for (int g = 0; g < 4; g++) { int I = i + nb[g][0], J = j + nb[g][1]; if (I < 0 || I >= nx || J >= ny) continue; p[s] = o; q[s] = J * nx + I; len[s] = Math.hypot(nb[g][0] * a, nb[g][1] * b); k[s++] = E * T * (g < 2 ? 0.75 : 0.375); } }
        double bx = u * w, by = v * d, mb = 0.0249, kb = mb * Math.pow(Math.PI / 0.003, 2), ln = Math.log(hardE), ze = -ln / Math.sqrt(Math.PI * Math.PI + ln * ln), cb = 2 * ze * Math.sqrt(kb * mb), bz = 0, bv = speed, free = 0, R = 0.012, sum = 0; double[] g = new double[n];      // 3 ms: how long a hollow ball touches something hard (guess)
        for (int o = 0; o < n; o++) { double r2 = (x[o] - bx) * (x[o] - bx) + (y[o] - by) * (y[o] - by); g[o] = Math.exp(-r2 / (2 * R * R)); sum += g[o]; } for (int o = 0; o < n; o++) g[o] /= sum;
        for (double t = 0; t < 0.15; t += dt) {
            Arrays.fill(fx, 0); Arrays.fill(fy, 0); Arrays.fill(fz, 0);
            for (int i = 0; i < s; i++) { int A = p[i], B = q[i]; double dx = x[B] - x[A], dy = y[B] - y[A], dz = z[B] - z[A], l = Math.sqrt(dx * dx + dy * dy + dz * dz), r = ((vx[B] - vx[A]) * dx + (vy[B] - vy[A]) * dy + (vz[B] - vz[A]) * dz) / l, f = (k[i] * (l - len[i]) + 2 * LOSS * Math.sqrt(k[i] * m) * r) / l; fx[A] += f * dx; fy[A] += f * dy; fz[A] += f * dz; fx[B] -= f * dx; fy[B] -= f * dy; fz[B] -= f * dz; }
            for (int j = 0; j < ny; j++) for (int i = 0; i < nx; i++) { int o = j * nx + i; lap[o] = (i > 0 && i < nx - 1 ? (z[o - 1] - 2 * z[o] + z[o + 1]) / (a * a) : 0) + (j > 0 && j < ny - 1 ? (z[o - nx] - 2 * z[o] + z[o + nx]) / (b * b) : 0); }
            for (int j = 0; j < ny; j++) for (int i = 0; i < nx; i++) { int o = j * nx + i; double M = -D * lap[o] * a * b; if (i > 0 && i < nx - 1) { fz[o - 1] += M / (a * a); fz[o + 1] += M / (a * a); fz[o] -= 2 * M / (a * a); } if (j > 0 && j < ny - 1) { fz[o - nx] += M / (b * b); fz[o + nx] += M / (b * b); fz[o] -= 2 * M / (b * b); } }
            double sz = 0, sv = 0; for (int o = 0; o < n; o++) { sz += g[o] * z[o]; sv += g[o] * vz[o]; }
            double f = kb * (bz - sz) + cb * (bv - sv); if (bz < sz || f < 0) { f = 0; if (bz < sz && bv < 0) free += dt; } else free = 0; if (free > 0.012) break; bv -= f / mb * dt; bz += bv * dt;
            for (int o = 0; o < n; o++) { if (held[o / nx][o % nx]) {      // a cable tie: free inside its play, then it catches (nylon on plastic: mostly dead)
                double ex = x[o] - (o % nx) * a, ey = y[o] - (o / nx) * b, r = Math.sqrt(ex * ex + ey * ey + z[o] * z[o]); if (PLAY == 0) continue; if (r > PLAY) { double c = 2 * 0.5 * Math.sqrt(TIE * m), vr = (vx[o] * ex + vy[o] * ey + vz[o] * z[o]) / r, F = -Math.max(0, TIE * (r - PLAY) + c * vr) / r; fx[o] += F * ex; fy[o] += F * ey; fz[o] += F * z[o]; } }
                vx[o] += fx[o] / m * dt; vy[o] += fy[o] / m * dt; vz[o] += (fz[o] + f * g[o]) / m * dt; x[o] += vx[o] * dt; y[o] += vy[o] * dt; z[o] += vz[o] * dt; }
        }
        return Math.max(0, -bv / speed); }
    static boolean[][] ties(int nx, int ny, boolean allRound) { boolean[][] h = new boolean[ny][nx]; for (int i = 0; i < nx; i += 3) h[0][i] = h[ny - 1][i] = true; h[0][nx - 1] = h[ny - 1][nx - 1] = true; if (allRound) for (int j = 0; j < ny; j += 3) h[j][0] = h[j][nx - 1] = true; return h; }
    public static void main(String[] a) {
        double cm = a.length > 0 ? Double.parseDouble(a[0]) : 25, e = P.bounce(cm); System.out.printf(Locale.US, "ball comes back to %.0f cm from 100 cm on something hard (keeps %.2f of the speed). Play of the cable ties %.1f mm%n", cm, e, PLAY * 1000);
        for (int k = 0; k < 2; k++) { double all = 0; int n = 0; System.out.println(k == 0 ? "BACK skin (tied all round, 51 x 30 cm)" : "BOTTOM skin (held by the 2 ribs, 51 x 25 cm between them)");
            for (double sp : new double[]{1, 2, 3.5, 5}) { System.out.printf(Locale.US, "  %.1f m/s:", sp); for (double[] w : new double[][]{{0.5, 0.5}, {0.3, 0.4}, {0.5, 0.2}, {0.15, 0.5}, {0.2, 0.2}}) { double r = rebound(0.51, k == 0 ? 0.30 : 0.25, w[0], w[1], sp, e, ties(25, 13, k == 0), 25, 13); System.out.printf(Locale.US, "  %.2f", r); if (sp > 1.5) { all += r; n++; } } System.out.println("   (middle, off the middle, near an edge, near a side, near a corner)"); }
            System.out.printf(Locale.US, "  2-5 m/s on average %.2f = comes back to %.0f cm%n", all / n, 100 * all / n * all / n); }
    }
}
