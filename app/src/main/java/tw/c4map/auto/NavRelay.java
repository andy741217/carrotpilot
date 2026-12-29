package tw.c4map.auto;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.net.Inet4Address;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.net.Proxy;
import java.net.ServerSocket;
import java.net.Socket;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.ArrayDeque;
import java.util.Date;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.TimeUnit;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

/**
 * 車機裡的 c4tbt 連不到手機熱點上的 C4，手機兩邊都連得到，所以替它轉問「下一個彎」。
 * 自己每秒問 C4 一次並記著答案：儀表一聽到「沒有導航」就馬上清掉箭頭，所以斷幾秒、重新規劃路線時先給上一個答案。
 * 只回答 GET /nav.txt，只回答區網裡的裝置，其他一律 404。Google Maps 自己在導航時說沒有，儀表才不會有兩個來源。
 */
final class NavRelay {
    private static final byte[] NOTHING = "S\t2\n".getBytes(StandardCharsets.UTF_8);
    private static final long SECOND = 1_000_000_000L, HOLD = 12 * SECOND, ENDED = 8 * SECOND, WANTED = 15 * SECOND;
    private static final int TRIES = 3;
    private final int port;
    private final Supplier<String> c4;  // 會擋住執行緒，只在 poller 裡問
    private final BooleanSupplier google;
    private final ExecutorService workers = Executors.newFixedThreadPool(4);
    private final ScheduledExecutorService poller = Executors.newSingleThreadScheduledExecutor();
    private ServerSocket server;
    private volatile boolean yielding;
    private volatile byte[] lines;  // 上一個答案
    private volatile long heard, guided;  // C4 上次回答、上次說在導航的 nanoTime
    // 只在 poller 裡用
    private String host;
    private int failed;
    private long searched;
    private boolean broken;
    static volatile long asked;  // 車機上次來問的 nanoTime
    static volatile String status = "";
    private static final ArrayDeque<String> events = new ArrayDeque<>();

    NavRelay(int port, Supplier<String> c4, BooleanSupplier google) {
        this.port = port;
        this.c4 = c4;
        this.google = google;
    }

    void open(int listen) throws IOException {
        server = new ServerSocket();
        server.setReuseAddress(true);
        server.bind(new InetSocketAddress(listen));
        ServerSocket mine = server;
        new Thread(() -> {
            while (!mine.isClosed()) {
                try {
                    Socket one = mine.accept();
                    try { workers.execute(() -> answer(one)); } catch (RuntimeException e) { close(one); }
                } catch (IOException e) {
                    if (!mine.isClosed()) try { Thread.sleep(500); } catch (InterruptedException stop) { return; }
                }
            }
        }, "nav-relay").start();
        poller.scheduleWithFixedDelay(this::poll, 0, 1, TimeUnit.SECONDS);
    }

    void close() {
        try { if (server != null) server.close(); } catch (IOException e) { /* 已經關了 */ }
        workers.shutdownNow();
        poller.shutdownNow();
        status = "";
    }

    private static void close(Socket one) { try { one.close(); } catch (IOException e) { /* 已經關了 */ } }

    private void answer(Socket one) {
        try (Socket socket = one) {
            socket.setSoTimeout(1000);
            InetAddress from = socket.getInetAddress();
            if (!(from instanceof Inet4Address) || !from.isSiteLocalAddress() && !from.isLoopbackAddress()) return;
            String said = read(socket.getInputStream(), 2048, true);
            byte[] body = null;
            int code = 404;
            if (said.startsWith("GET /nav.txt ")) {
                long now = System.nanoTime();
                if (asked != 0 && now - asked > 5 * SECOND) note("車機隔了 " + (now - asked) / SECOND + " 秒才來問");
                asked = now;
                boolean other = google.getAsBoolean();
                if (other != yielding) note(other ? "Google Maps 在導航，儀表讓給它" : "Google Maps 導航結束");
                yielding = other;
                body = other ? NOTHING : lines != null && now - heard < HOLD ? lines : null;
                code = body == null ? 503 : 200;
            }
            if (body == null) body = new byte[0];
            ByteArrayOutputStream all = new ByteArrayOutputStream();
            all.write(("HTTP/1.0 " + code + " -\r\nContent-Type: text/plain; charset=utf-8\r\nContent-Length: " + body.length + "\r\n\r\n")
                .getBytes(StandardCharsets.US_ASCII));
            all.write(body);
            socket.getOutputStream().write(all.toByteArray());
        } catch (IOException | RuntimeException e) {
            // 車機下一秒會再問
        }
    }

    private void poll() {
        try {
            long now = System.nanoTime();
            if (host != null && (asked == 0 || now - asked > WANTED)) return;  // 車機沒在問就不吵 C4
            if (host == null) {
                if (searched != 0 && now - searched < 8 * SECOND) return;
                if (lines == null) status = "正在找 C4";
                host = c4.get();
                searched = System.nanoTime();
                failed = 0;
                if (host == null) status = "找不到 C4";
                return;
            }
            String said = ask(host);
            now = System.nanoTime();
            if (broken) note("C4 又有回答了，斷了 " + (now - heard) / SECOND + " 秒");
            broken = false;
            failed = 0;
            boolean active = said.startsWith("S\t1");
            if (active) {
                if (guided != 0 && now - guided > 3 * SECOND) note("C4 又在導航了，停了 " + (now - guided) / SECOND + " 秒");
                guided = now;
            }
            if (active || guided == 0 || now - guided > ENDED) {
                if (!active && guided != 0) {
                    note("C4 說導航結束");
                    guided = 0;
                }
                lines = said.getBytes(StandardCharsets.UTF_8);
                status = active ? "儀表導航中" : "C4 沒有在導航";
            }
            heard = now;
        } catch (IOException e) {
            if (!broken && heard != 0) note("C4 沒有回答：" + e.getMessage());
            broken = true;
            status = "C4 沒有回答：" + e.getMessage();
            if (++failed >= TRIES) {
                host = null;
                searched = 0;
            }
        } catch (RuntimeException e) {  // 丟出去的話，之後就不會再問
            status = "出錯：" + e;
        }
    }

    private String ask(String to) throws IOException {
        try (Socket socket = new Socket(Proxy.NO_PROXY)) {
            socket.connect(new InetSocketAddress(to, port), 1500);
            socket.setSoTimeout(1500);
            socket.getOutputStream().write(("GET /nav.txt HTTP/1.0\r\nHost: " + to + ":" + port + "\r\n\r\n").getBytes(StandardCharsets.US_ASCII));
            String said = read(socket.getInputStream(), 8192, false);
            int end = said.indexOf("\r\n\r\n");
            if (end < 0 || !said.startsWith("HTTP/1.") || !said.startsWith(" 200", 8)) throw new IOException("C4 要先更新");
            return said.substring(end + 4);
        }
    }

    private static void note(String text) {
        synchronized (events) {
            events.addLast(new SimpleDateFormat("HH:mm:ss", Locale.ROOT).format(new Date()) + " " + text);
            while (events.size() > 8) events.removeFirst();
        }
    }

    /** 中斷的紀錄，給設定頁看。 */
    static String history() {
        synchronized (events) { return String.join("\n", events); }
    }

    /** 讀到對方說完，或只讀到標頭結束。 */
    private static String read(InputStream in, int most, boolean head) throws IOException {
        ByteArrayOutputStream all = new ByteArrayOutputStream();
        byte[] part = new byte[1024];
        for (int n; all.size() < most && (n = in.read(part)) > 0; ) {
            all.write(part, 0, n);
            if (head && new String(all.toByteArray(), StandardCharsets.UTF_8).contains("\r\n\r\n")) break;
        }
        return new String(all.toByteArray(), StandardCharsets.UTF_8);
    }
}
