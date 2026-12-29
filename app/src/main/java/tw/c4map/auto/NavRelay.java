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
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

/**
 * 車機裡的 c4tbt 連不到手機熱點上的 C4，手機兩邊都連得到，所以替它轉問「下一個彎」。
 * 只回答 GET /nav.txt，只回答區網裡的裝置，其他一律 404。Google Maps 自己在導航時說沒有，儀表才不會有兩個來源。
 */
final class NavRelay {
    private static final byte[] NOTHING = "S\t2\n".getBytes(StandardCharsets.UTF_8);
    private final int port;
    private final Supplier<String> c4;  // 會擋住執行緒
    private final BooleanSupplier google;
    private final ExecutorService workers = Executors.newFixedThreadPool(4), search = Executors.newSingleThreadExecutor();
    private ServerSocket server;
    private volatile String host;
    private volatile boolean searching;
    private volatile long searched;
    static volatile long asked;  // 車機上次來問的 nanoTime
    static volatile String status = "";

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
        find();  // 車機問的時候才不用等
    }

    void close() {
        try { if (server != null) server.close(); } catch (IOException e) { /* 已經關了 */ }
        workers.shutdownNow();
        search.shutdownNow();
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
                asked = System.nanoTime();
                body = google.getAsBoolean() ? NOTHING : ask();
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

    /** C4 的回答，沒有就是 null。車機只等 0.9 秒。 */
    private byte[] ask() {
        String now = host;
        if (now == null) {
            find();
            status = "正在找 C4";
            return null;
        }
        try (Socket socket = new Socket(Proxy.NO_PROXY)) {
            socket.connect(new InetSocketAddress(now, port), 350);
            socket.setSoTimeout(400);
            socket.getOutputStream().write(("GET /nav.txt HTTP/1.0\r\nHost: " + now + ":" + port + "\r\n\r\n").getBytes(StandardCharsets.US_ASCII));
            String said = read(socket.getInputStream(), 8192, false);
            int end = said.indexOf("\r\n\r\n");
            if (end < 0 || !said.startsWith("HTTP/1.") || !said.startsWith(" 200", 8)) throw new IOException("C4 要先更新");
            String lines = said.substring(end + 4);
            status = lines.startsWith("S\t1") ? "儀表導航中" : "C4 沒有在導航";
            return lines.getBytes(StandardCharsets.UTF_8);
        } catch (IOException e) {
            status = "C4 沒有回答：" + e.getMessage();
            host = null;
            return null;
        }
    }

    private void find() {
        if (searching || searched != 0 && System.nanoTime() - searched < 10_000_000_000L) return;
        searching = true;
        try {
            search.execute(() -> {
                try { host = c4.get(); } finally {
                    searched = System.nanoTime();
                    searching = false;
                }
            });
        } catch (RuntimeException e) {
            searching = false;
        }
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
