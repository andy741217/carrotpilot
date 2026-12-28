package tw.c4map.auto;

import android.app.Activity;
import android.content.Intent;
import android.content.res.Configuration;
import android.os.Build;
import android.os.Bundle;
import android.view.Display;
import android.view.DisplayCutout;
import android.view.KeyEvent;
import android.view.View;
import android.view.WindowInsets;
import android.view.WindowInsetsController;
import android.view.WindowManager;

/** 座艙：全螢幕的 C4 畫面。手機、平板、盒子和 Android Auto（停車時）都是這一個。 */
@SuppressWarnings("deprecation")
public final class CockpitActivity extends Activity {
    private MapPage page;
    private Settings settings;
    private String stamp;

    @Override protected void onCreate(Bundle state) {
        super.onCreate(state);
        settings = new Settings(this);
        stamp = settings.stamp();
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        if (Build.VERSION.SDK_INT >= 28) {
            WindowManager.LayoutParams layout = getWindow().getAttributes();
            layout.layoutInDisplayCutoutMode = WindowManager.LayoutParams.LAYOUT_IN_DISPLAY_CUTOUT_MODE_SHORT_EDGES;
            getWindow().setAttributes(layout);
        }
        page = new MapPage(this, onCar(), this::openSettings);
        page.setOnApplyWindowInsetsListener((view, insets) -> {
            int left = insets.getSystemWindowInsetLeft(), top = insets.getSystemWindowInsetTop();
            int right = insets.getSystemWindowInsetRight(), bottom = insets.getSystemWindowInsetBottom();
            DisplayCutout hole = Build.VERSION.SDK_INT >= 28 ? insets.getDisplayCutout() : null;
            if (hole != null) {
                left = Math.max(left, hole.getSafeInsetLeft());
                top = Math.max(top, hole.getSafeInsetTop());
                right = Math.max(right, hole.getSafeInsetRight());
                bottom = Math.max(bottom, hole.getSafeInsetBottom());
            }
            page.inset(left, top, right, bottom);
            return insets;
        });
        setContentView(page);
        fullScreen();
    }

    /** 從設定回來，有改才重開頁面。 */
    @Override protected void onStart() {
        super.onStart();
        String now = settings.stamp();
        if (!now.equals(stamp)) page.connect();
        stamp = now;
    }

    @Override public void onWindowFocusChanged(boolean focused) {
        super.onWindowFocusChanged(focused);
        if (focused) fullScreen();
    }

    @Override public void onConfigurationChanged(Configuration now) {
        super.onConfigurationChanged(now);
        page.car(onCar());
        fullScreen();
    }

    /** 盒子遙控器的選單鍵。 */
    @Override public boolean onKeyUp(int code, KeyEvent event) {
        if (code != KeyEvent.KEYCODE_MENU || onCar()) return super.onKeyUp(code, event);
        openSettings();
        return true;
    }

    @Override protected void onDestroy() {
        page.close();
        super.onDestroy();
    }

    private void openSettings() { if (!onCar()) startActivity(new Intent(this, SettingsActivity.class)); }

    /** Android Auto 把 App 開在自己的螢幕上，不是裝置的主螢幕。 */
    private boolean onCar() {
        return getSystemService(WindowManager.class).getDefaultDisplay().getDisplayId() != Display.DEFAULT_DISPLAY;
    }

    private void fullScreen() {
        if (onCar()) return;  // 車機上的系統列由 Android Auto 管
        if (Build.VERSION.SDK_INT >= 30) {
            getWindow().setDecorFitsSystemWindows(false);
            WindowInsetsController bars = getWindow().getInsetsController();
            if (bars == null) return;
            bars.setSystemBarsBehavior(WindowInsetsController.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE);
            bars.hide(WindowInsets.Type.systemBars());
        } else {
            getWindow().getDecorView().setSystemUiVisibility(View.SYSTEM_UI_FLAG_IMMERSIVE_STICKY
                | View.SYSTEM_UI_FLAG_FULLSCREEN | View.SYSTEM_UI_FLAG_HIDE_NAVIGATION | View.SYSTEM_UI_FLAG_LAYOUT_STABLE
                | View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN | View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION);
        }
    }
}
