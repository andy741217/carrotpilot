package tw.c4map.auto;

import android.content.Context;
import android.content.SharedPreferences;

/** 存在手機裡的幾個設定。 */
final class Settings {
    private final SharedPreferences store;

    Settings(Context context) { store = context.getSharedPreferences("c4", Context.MODE_PRIVATE); }

    /** 自己填的 C4 位址，空白就自動找。 */
    String address() { return store.getString("address", ""); }
    void address(String value) { store.edit().putString("address", value.trim()).apply(); }

    /** 上次連成功的位址。 */
    String last() { return store.getString("last", ""); }
    void last(String value) { store.edit().putString("last", value).apply(); }

    /** 放大比例（百分比）；車機和這台裝置自己的螢幕分開記。 */
    int zoom(boolean car) { return store.getInt(car ? "car_zoom" : "own_zoom", 100); }
    void zoom(boolean car, int value) { store.edit().putInt(car ? "car_zoom" : "own_zoom", value).apply(); }

    /** "/" 是地圖，"/tesla" 是 tesla view。 */
    String page() { return store.getString("page", "/"); }
    void page(String value) { store.edit().putString("page", value).apply(); }

    /** 把 Google Maps 的導航傳給 C4。 */
    boolean guide() { return store.getBoolean("guide", false); }
    void guide(boolean value) { store.edit().putBoolean("guide", value).apply(); }

    /** 把 C4 地圖的下一個彎轉給車機裡的 c4tbt。 */
    boolean relay() { return store.getBoolean("relay", false); }
    void relay(boolean value) { store.edit().putBoolean("relay", value).apply(); }

    /** 有變就表示畫面要重開。 */
    String stamp() { return address() + "|" + page() + "|" + zoom(false) + "|" + zoom(true); }
}
