package tw.c4map.auto;

import android.app.Activity;
import android.os.Bundle;
import android.view.WindowInsets;

/** 停車時整頁開在車機上，觸控完全正常；車一動 Android Auto 會自己關掉它。 */
public final class ParkedActivity extends Activity {
    private MapPage page;

    @Override protected void onCreate(Bundle state) {
        super.onCreate(state);
        page = new MapPage(this);
        page.setOnApplyWindowInsetsListener((view, insets) -> {
            page.inset(insets.getSystemWindowInsetLeft(), insets.getSystemWindowInsetTop(),
                insets.getSystemWindowInsetRight(), insets.getSystemWindowInsetBottom());
            return insets;
        });
        setContentView(page);
    }

    @Override protected void onDestroy() {
        page.close();
        super.onDestroy();
    }
}
