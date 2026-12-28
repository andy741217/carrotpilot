package tw.c4map.auto;

import android.app.Activity;
import android.os.Bundle;

/** 整頁的 C4 地圖，手機上預覽用。 */
public final class ParkedActivity extends Activity {
    private MapPage page;

    @Override protected void onCreate(Bundle state) {
        super.onCreate(state);
        page = show(this);
    }

    @Override protected void onDestroy() {
        page.close();
        super.onDestroy();
    }

    /** 把整頁地圖放進任何一個 Activity，邊距跟著那個螢幕走。 */
    @SuppressWarnings("deprecation")
    static MapPage show(Activity activity) {
        MapPage page = new MapPage(activity);
        page.setOnApplyWindowInsetsListener((view, insets) -> {
            page.inset(insets.getSystemWindowInsetLeft(), insets.getSystemWindowInsetTop(),
                insets.getSystemWindowInsetRight(), insets.getSystemWindowInsetBottom());
            return insets;
        });
        activity.setContentView(page);
        return page;
    }
}
