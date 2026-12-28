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

    /** 車機上的放大比例（百分比）。 */
    int zoom() { return store.getInt("zoom", 125); }
    void zoom(int value) { store.edit().putInt("zoom", value).apply(); }

    /** "/" 是地圖，"/tesla" 是 tesla view。 */
    String page() { return store.getString("page", "/"); }
    void page(String value) { store.edit().putString("page", value).apply(); }
}
