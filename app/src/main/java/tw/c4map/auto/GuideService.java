package tw.c4map.auto;

import android.annotation.SuppressLint;
import android.app.Notification;
import android.content.ComponentName;
import android.content.ContentResolver;
import android.content.ContentValues;
import android.content.Context;
import android.graphics.Bitmap;
import android.graphics.Canvas;
import android.graphics.drawable.Drawable;
import android.graphics.drawable.Icon;
import android.net.Uri;
import android.os.Build;
import android.os.Bundle;
import android.provider.MediaStore;
import android.service.notification.NotificationListenerService;
import android.service.notification.StatusBarNotification;
import android.util.Base64;
import android.view.View;
import android.view.ViewGroup;
import android.widget.FrameLayout;
import android.widget.RemoteViews;
import android.widget.TextView;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.OutputStream;
import java.nio.charset.StandardCharsets;
import java.util.HashMap;
import java.util.Map;

/**
 * 讀 Google Maps 導航通知的那一行字，例如「50 公尺 · 向左轉進入某某路」，使用者打開「傳給 C4」時交給 GuideSender。
 * 只看 Google Maps 導航中的通知，其他的不讀內容也不存。完整紀錄只放在記憶體，按「存成檔案」才會寫到下載資料夾，不會自動傳出去。
 */
public final class GuideService extends NotificationListenerService {
    static final String MAPS = "com.google.android.apps.maps";
    private static final int MOST = 200, MOST_ICONS = 60, ICON = 96;
    private static final Object LOCK = new Object();
    private static final JSONArray seen = new JSONArray();
    private static final Map<String, Integer> pictures = new HashMap<>();
    private static final JSONArray icons = new JSONArray();
    private static String last = "";
    private static volatile boolean connected;
    private GuideSender sender;
    private NavRelay relay;
    private volatile boolean guiding;  // Google Maps 正在導航
    private static GuideService running;

    static boolean allowed(Context context) {
        String all = android.provider.Settings.Secure.getString(context.getContentResolver(), "enabled_notification_listeners");
        return all != null && all.contains(new ComponentName(context, GuideService.class).flattenToString());
    }

    /** 給設定頁看的一行。 */
    static String status(Context context) {
        if (!allowed(context)) return "還沒有權限";
        synchronized (LOCK) {
            return (connected ? "正在等 Google Maps 導航" : "有權限，還沒啟動；沒反應就重開手機") + "\n收到 " + seen.length() + " 筆，圖示 " + icons.length() + " 種"
                + (last.isEmpty() ? "" : "\n最後一筆：" + last)
                + (GuideSender.status().isEmpty() ? "" : "\n" + GuideSender.status())
                + (!new Settings(context).relay() ? "" : "\n車機儀表：" + (NavRelay.asked == 0 ? "車機還沒來問" : System.nanoTime() - NavRelay.asked > 10_000_000_000L
                    ? "車機沒有再來問" : NavRelay.status) + (NavRelay.status.startsWith("開不起來") ? "，" + NavRelay.status : "")
                    + (NavRelay.history().isEmpty() ? "" : "\n中斷紀錄：\n" + NavRelay.history()));
        }
    }

    @Override public void onListenerConnected() {
        connected = true;
        running = this;
        if (sender == null) sender = new GuideSender(new Settings(this));
        relay();
        try {
            StatusBarNotification[] now = getActiveNotifications();
            if (now != null) for (StatusBarNotification one : now) onNotificationPosted(one);
        } catch (RuntimeException e) {
            // 等下一則
        }
    }

    @Override public void onListenerDisconnected() {
        connected = false;
        stop();
    }

    @Override public void onDestroy() {
        stop();
        super.onDestroy();
    }

    /** 照設定打開或關掉給車機的轉送。 */
    private void relay() {
        Settings settings = new Settings(this);
        if (!settings.relay()) {
            if (relay != null) relay.close();
            relay = null;
        } else if (relay == null) {
            relay = new NavRelay(Finder.PORT, () -> Finder.find(settings), () -> guiding);
            try { relay.open(Finder.PORT); }
            catch (java.io.IOException e) {
                relay.close();
                relay = null;
                NavRelay.status = "開不起來：" + e.getMessage();
            }
        }
    }

    /** 設定頁改了開關。 */
    static void changed() { if (running != null) running.relay(); }

    /** C4 幾秒沒收到就當作沒有導航。 */
    private void stop() {
        if (running == this) running = null;
        if (relay != null) relay.close();
        relay = null;
        guiding = false;
        if (sender != null) sender.close();
        sender = null;
    }

    @Override public void onNotificationPosted(StatusBarNotification posted) {
        if (posted == null || !MAPS.equals(posted.getPackageName())) return;
        Notification note = posted.getNotification();
        if (!guiding(note)) return;
        guiding = routed(note);
        if (sender != null) sender.say(guiding ? text(note.extras, Notification.EXTRA_TITLE).trim() : "");
        try {
            keep(note);
        } catch (JSONException | RuntimeException e) {
            synchronized (LOCK) { last = "讀不懂：" + e; }
        }
    }

    @Override public void onNotificationRemoved(StatusBarNotification gone) {
        if (gone == null || !MAPS.equals(gone.getPackageName()) || !guiding(gone.getNotification())) return;
        if (stillGuiding(gone.getKey())) return;  // 有時同時掛兩則，另一則還在
        guiding = false;
        if (sender != null) sender.say("");
        synchronized (LOCK) {
            try { add(new JSONObject().put("removed", true)); } catch (JSONException e) { /* 不會發生 */ }
        }
    }

    /** 有目的地才算在導航。地圖只是開在 Android Auto 上時，也會一直掛著一則通知，只寫目前的路名，沒有路程也沒有距離。 */
    private static boolean routed(Notification note) {
        return note.extras != null && (note.extras.getInt(Notification.EXTRA_PROGRESS_MAX, 0) > 0
            || text(note.extras, Notification.EXTRA_TITLE).contains(" · "));
    }

    private boolean stillGuiding(String except) {
        try {
            StatusBarNotification[] now = getActiveNotifications();
            if (now != null) for (StatusBarNotification one : now)
                if (MAPS.equals(one.getPackageName()) && !one.getKey().equals(except) && guiding(one.getNotification())
                    && routed(one.getNotification())) return true;
        } catch (RuntimeException e) {
            // 問不到就當作結束了
        }
        return false;
    }

    /** 導航中的通知一直掛著。旅程回顧、帳號之類的一般通知不看。 */
    private static boolean guiding(Notification note) {
        return note != null && ((note.flags & (Notification.FLAG_ONGOING_EVENT | Notification.FLAG_FOREGROUND_SERVICE)) != 0
            || Notification.CATEGORY_NAVIGATION.equals(note.category));
    }

    private void keep(Notification note) throws JSONException {
        JSONObject out = new JSONObject();
        out.put("category", note.category).put("ongoing", (note.flags & Notification.FLAG_ONGOING_EVENT) != 0);
        if (Build.VERSION.SDK_INT >= 26) out.put("channel", note.getChannelId());
        Bundle extras = note.extras;
        JSONObject texts = new JSONObject();
        if (extras != null) for (String key : extras.keySet()) {
            Object value = extras.get(key);
            if (value instanceof CharSequence || value instanceof Number || value instanceof Boolean) texts.put(key, value.toString());
            else if (value != null) texts.put(key, "<" + value.getClass().getSimpleName() + ">");
        }
        out.put("extras", texts);
        JSONObject pics = new JSONObject();
        picture(pics, "large", note.getLargeIcon());
        picture(pics, "small", note.getSmallIcon());
        if (extras != null) for (String key : extras.keySet()) {
            Object value = extras.get(key);
            if (value instanceof Icon) picture(pics, key, (Icon) value);
            else if (value instanceof Bitmap) picture(pics, key, Icon.createWithBitmap((Bitmap) value));
        }
        out.put("icons", pics);
        views(out, "view", note.contentView);
        views(out, "bigView", note.bigContentView);
        String title = text(extras, Notification.EXTRA_TITLE), body = text(extras, Notification.EXTRA_TEXT);
        synchronized (LOCK) {
            last = title + "｜" + body;
            add(out);
        }
    }

    private static String text(Bundle extras, String key) {
        CharSequence value = extras == null ? null : extras.getCharSequence(key);
        return value == null ? "" : value.toString();
    }

    /** 一樣的內容只留一次。要拿著 LOCK 才能呼叫。 */
    private static void add(JSONObject one) throws JSONException {
        String now = one.toString();
        JSONObject before = seen.length() == 0 ? null : seen.getJSONObject(seen.length() - 1);
        if (before != null && now.equals(before.optString("same"))) return;
        one.put("same", now).put("t", System.currentTimeMillis());
        if (seen.length() >= MOST) seen.remove(0);
        seen.put(one);
    }

    /** 圖示縮成 96 點的 PNG，同一張只存一次，紀錄裡放編號。 */
    private void picture(JSONObject out, String name, Icon icon) throws JSONException {
        if (icon == null) return;
        Drawable drawable = icon.loadDrawable(this);
        if (drawable == null) {
            out.put(name, "讀不到，類型 " + (Build.VERSION.SDK_INT >= 28 ? icon.getType() : 0));
            return;
        }
        Bitmap bitmap = Bitmap.createBitmap(ICON, ICON, Bitmap.Config.ARGB_8888);
        drawable.setBounds(0, 0, ICON, ICON);
        drawable.draw(new Canvas(bitmap));
        ByteArrayOutputStream bytes = new ByteArrayOutputStream();
        bitmap.compress(Bitmap.CompressFormat.PNG, 100, bytes);
        bitmap.recycle();
        String png = Base64.encodeToString(bytes.toByteArray(), Base64.NO_WRAP);
        synchronized (LOCK) {
            Integer number = pictures.get(png);
            if (number == null && icons.length() < MOST_ICONS) {
                number = icons.length();
                pictures.put(png, number);
                icons.put(png);
            }
            out.put(name, number == null ? -1 : number);
        }
    }

    /** 舊式通知把字放在自訂畫面裡。 */
    @SuppressLint("ResourceType")
    private void views(JSONObject out, String name, RemoteViews views) throws JSONException {
        if (views == null) return;
        JSONArray found = new JSONArray();
        try {
            Context maps = createPackageContext(MAPS, Context.CONTEXT_RESTRICTED);
            collect(views.apply(maps, new FrameLayout(this)), found);
        } catch (Exception e) {
            found.put("讀不到：" + e.getClass().getSimpleName());
        }
        out.put(name, found);
    }

    private static void collect(View view, JSONArray found) {
        if (view instanceof TextView && ((TextView) view).length() > 0) {
            String id = "";
            try { id = view.getResources().getResourceEntryName(view.getId()); } catch (RuntimeException e) { /* 沒有名字 */ }
            found.put(id + "=" + ((TextView) view).getText());
        }
        if (view instanceof ViewGroup) for (int i = 0; i < ((ViewGroup) view).getChildCount(); i++) collect(((ViewGroup) view).getChildAt(i), found);
    }

    /** 寫到「下載」，傳回檔名，沒有紀錄就是 null。會擋住執行緒。 */
    static String save(Context context) throws IOException, JSONException {
        if (Build.VERSION.SDK_INT < 29) throw new IOException("需要 Android 10 以上");
        byte[] data;
        synchronized (LOCK) {
            if (seen.length() == 0) return null;
            JSONArray clean = new JSONArray();
            for (int i = 0; i < seen.length(); i++) {
                JSONObject one = new JSONObject(seen.getJSONObject(i).toString());
                one.remove("same");
                clean.put(one);
            }
            data = new JSONObject().put("version", 1).put("notifications", clean).put("icons", icons).toString().getBytes(StandardCharsets.UTF_8);
        }
        String name = "c4-gmaps-" + System.currentTimeMillis() / 1000 + ".txt";
        ContentValues about = new ContentValues();
        about.put(MediaStore.MediaColumns.DISPLAY_NAME, name);
        about.put(MediaStore.MediaColumns.MIME_TYPE, "text/plain");
        ContentResolver store = context.getContentResolver();
        Uri uri = store.insert(MediaStore.Downloads.EXTERNAL_CONTENT_URI, about);
        if (uri == null) throw new IOException("不能寫到下載資料夾");
        try (OutputStream out = store.openOutputStream(uri)) {
            if (out == null) throw new IOException("不能寫到下載資料夾");
            out.write(data);
        }
        return name;
    }
}
