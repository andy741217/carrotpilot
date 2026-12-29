package tw.c4map.auto;

import org.json.JSONObject;

import java.io.IOException;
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
    private static volatile String status = "";
    private static volatile long at;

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
                tell("");
                return;
            }
            if (host == null) {
                long time = System.nanoTime();
                if (searched != 0 && time - searched < SEARCH_AGAIN * 1_000_000L) return;
                tell("正在找 C4…");
                host = Finder.find(settings);
                searched = System.nanoTime();
                if (host == null) {
                    tell("找不到 C4，20 秒後再找");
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
            tell(now.isEmpty() ? "導航結束" : "C4 有收到（" + (mode == 0 ? "但 C4 的設定還是「關」" : mode == 1 ? "只顯示" : mode == 2 ? "打燈＋減速" : "打燈＋減速＋轉彎") + "）");
        } catch (IOException e) {
            tell("傳不過去（" + host + "）：" + e.getMessage());
            host = null;
        } catch (Exception e) {  // 丟出去的話，之後就不會再重送
            tell("傳不過去：" + e);
        }
    }

    /** 斷掉就馬上再試一次。 */
    private static int post(String host, String text) throws IOException, org.json.JSONException {
        String answer;
        try { answer = Post.json(host, Finder.PORT, "/google", text); }
        catch (IOException e) { answer = Post.json(host, Finder.PORT, "/google", text); }
        return new JSONObject(answer).getInt("mode");
    }

    private static void tell(String text) { status = text; at = System.nanoTime(); }

    /** 給設定頁看的一行，太久以前的會寫出來。 */
    static String status() {
        long old = (System.nanoTime() - at) / 1_000_000_000L;
        return status.isEmpty() || old < 5 ? status : status + "（" + old + " 秒前）";
    }
}
