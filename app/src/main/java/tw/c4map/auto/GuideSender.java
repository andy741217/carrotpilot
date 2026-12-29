package tw.c4map.auto;

import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.Proxy;
import java.net.URL;
import java.nio.charset.StandardCharsets;
import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.TimeUnit;

/**
 * 把 Google Maps 導航的那一行字傳給同一個區網裡的 C4，由 C4 判斷方向和距離。使用者在設定頁打開才會傳。
 * 字一變就馬上傳，之後每 2 秒重送一次，C4 收不到就當作沒有導航。
 */
final class GuideSender {
    private static final int REPEAT = 2000, SEARCH_AGAIN = 20000;
    private final Settings settings;
    private final ScheduledExecutorService worker = Executors.newSingleThreadScheduledExecutor();
    private final Object lock = new Object();
    private String title = "";
    private long id, since;  // since 是 nanoTime
    private boolean told = true;  // 結束有沒有告訴 C4
    // 只在 worker 裡用
    private String host;
    private long searched;
    static volatile String status = "";

    GuideSender(Settings settings) {
        this.settings = settings;
        worker.scheduleWithFixedDelay(this::send, REPEAT, REPEAT, TimeUnit.MILLISECONDS);
    }

    /** 空字串是導航結束。 */
    void say(String now) {
        synchronized (lock) {
            if (now.equals(title)) return;
            title = now;
            id = Math.max(System.currentTimeMillis(), id + 1);
            since = System.nanoTime();
            told = false;
        }
        try { worker.execute(this::send); } catch (RuntimeException e) { /* 已經關了 */ }
    }

    void close() { worker.shutdownNow(); }

    private void send() {
        try {
            String now;
            long number, start;
            synchronized (lock) {
                if (title.isEmpty() && told) return;
                now = title;
                number = id;
                start = since;
            }
            if (!settings.guide()) {
                status = "";
                return;
            }
            if (host == null) {
                long time = System.nanoTime();
                if (searched != 0 && time - searched < SEARCH_AGAIN * 1_000_000L) return;
                status = "正在找 C4…";
                host = Finder.find(settings);
                searched = System.nanoTime();
                if (host == null) {
                    status = "找不到 C4，20 秒後再找";
                    return;
                }
                // 找的時候可能已經換了一句，下面要傳新的
                synchronized (lock) {
                    now = title;
                    number = id;
                    start = since;
                }
            }
            JSONObject body = new JSONObject().put("id", number).put("title", now.length() > 300 ? now.substring(0, 300) : now)
                .put("age", (System.nanoTime() - start) / 1e9);
            int mode = post(host, body.toString());
            synchronized (lock) { if (number == id) told = true; }
            status = now.isEmpty() ? "導航結束" : "C4 有收到（" + (mode == 0 ? "但 C4 的設定還是「關」" : mode == 1 ? "只顯示" : mode == 2 ? "打燈＋減速" : "打燈＋減速＋轉彎") + "）";
        } catch (IOException e) {
            status = "傳不過去：" + e.getMessage();
            host = null;
        } catch (Exception e) {  // 丟出去的話，之後就不會再重送
            status = "傳不過去：" + e;
        }
    }

    private static int post(String host, String text) throws IOException, org.json.JSONException {
        HttpURLConnection connection = (HttpURLConnection) new URL("http://" + host + ":" + Finder.PORT + "/google").openConnection(Proxy.NO_PROXY);
        try {
            byte[] data = text.getBytes(StandardCharsets.UTF_8);
            connection.setConnectTimeout(1500);
            connection.setReadTimeout(2000);
            connection.setInstanceFollowRedirects(false);
            connection.setRequestMethod("POST");
            connection.setRequestProperty("Content-Type", "application/json");
            connection.setDoOutput(true);
            connection.setFixedLengthStreamingMode(data.length);
            try (OutputStream out = connection.getOutputStream()) { out.write(data); }
            int code = connection.getResponseCode();
            if (code != 200) throw new IOException(code == 403 ? "C4 還是舊版，要先更新" : "C4 回答 " + code);
            ByteArrayOutputStream body = new ByteArrayOutputStream();
            try (InputStream in = connection.getInputStream()) {
                byte[] part = new byte[256];
                for (int n; body.size() < 4096 && (n = in.read(part)) > 0; ) body.write(part, 0, n);
            }
            return new JSONObject(new String(body.toByteArray(), StandardCharsets.UTF_8)).getInt("mode");
        } finally {
            connection.disconnect();
        }
    }
}
