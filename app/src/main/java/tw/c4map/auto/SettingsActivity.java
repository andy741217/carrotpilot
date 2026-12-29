package tw.c4map.auto;

import android.app.Activity;
import android.content.ActivityNotFoundException;
import android.content.ClipData;
import android.content.ClipboardManager;
import android.content.Intent;
import android.content.pm.PackageInfo;
import android.content.pm.PackageManager;
import android.net.Uri;
import android.os.Build;
import android.os.Bundle;
import android.text.InputType;
import android.view.View;
import android.webkit.WebView;
import android.widget.ArrayAdapter;
import android.widget.Button;
import android.widget.CheckBox;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.Spinner;
import android.widget.TextView;
import android.widget.Toast;

import java.io.IOException;

/** 設定、連線測試、新版通知，還有請使用者回報用的裝置資訊。 */
public final class SettingsActivity extends Activity {
    private static final String ANDROID_AUTO = "com.google.android.projection.gearhead";
    private static final int[] ZOOMS = {60, 75, 85, 100, 115, 125, 150, 175, 200, 250};
    private Settings settings;
    private LinearLayout list;
    private EditText address;
    private TextView guide;
    private Spinner own, car, page;

    @Override protected void onCreate(Bundle state) {
        super.onCreate(state);
        settings = new Settings(this);
        int gap = Math.round(20 * getResources().getDisplayMetrics().density);
        list = new LinearLayout(this);
        list.setOrientation(LinearLayout.VERTICAL);
        list.setPadding(gap, gap, gap, gap);

        Button update = button("", null);
        update.setVisibility(View.GONE);

        label("C4 位址（空白就自動找）");
        address = new EditText(this);
        address.setHint("例如 192.168.1.108");
        address.setInputType(InputType.TYPE_CLASS_TEXT | InputType.TYPE_TEXT_VARIATION_URI);
        address.setSingleLine();
        address.setText(settings.address());
        list.addView(address);
        TextView result = new TextView(this);
        Button test = button("測試連線", null);
        test.setOnClickListener(v -> test(test, result));
        result.setTextSize(16);
        list.addView(result);

        String[] names = new String[ZOOMS.length];
        for (int i = 0; i < ZOOMS.length; i++) names[i] = ZOOMS[i] + "%";
        label("這台裝置的畫面大小");
        own = choices(names, index(settings.zoom(false)));
        label("Android Auto 車機的畫面大小（下次打開時生效）");
        car = choices(names, index(settings.zoom(true)));
        label("先開哪一頁");
        page = choices(new String[]{"地圖", "tesla view"}, "/tesla".equals(settings.page()) ? 1 : 0);

        if (!getPackageName().endsWith(".drive")) guide();
        button("回到座艙", v -> finish());
        String info = info();
        label("\n" + info);
        button("複製裝置資訊（回報問題用）", v -> {
            getSystemService(ClipboardManager.class).setPrimaryClip(ClipData.newPlainText("C4 座艙", info));
            Toast.makeText(this, "已複製", Toast.LENGTH_SHORT).show();
        });
        if (version(ANDROID_AUTO) != null)
            button("車機找不到？到這裡強制停止 Android Auto", v -> open(new Intent(
                android.provider.Settings.ACTION_APPLICATION_DETAILS_SETTINGS, Uri.parse("package:" + ANDROID_AUTO))));

        ScrollView scroll = new ScrollView(this);
        scroll.setFitsSystemWindows(true);
        scroll.addView(list);
        setContentView(scroll);
        if (!getPackageName().endsWith(".drive")) lookForUpdate(update);  // 行車版由 Google Play 更新
    }

    @Override protected void onPause() {
        if (guide != null) guide.removeCallbacks(refresh);
        settings.address(address.getText().toString().trim().replaceFirst("^https?://", "").replaceFirst("[:/].*$", ""));
        settings.zoom(false, ZOOMS[own.getSelectedItemPosition()]);
        settings.zoom(true, ZOOMS[car.getSelectedItemPosition()]);
        settings.page(page.getSelectedItemPosition() == 1 ? "/tesla" : "/");
        super.onPause();
    }

    /** 讀 Google Maps 導航通知，傳給 C4。 */
    private void guide() {
        label("\nGoogle Maps 導航：只讀 Google Maps 導航中的通知");
        guide = new TextView(this);
        guide.setTextSize(16);
        list.addView(guide);
        CheckBox give = new CheckBox(this);
        give.setText("傳給 C4（只在同一個 Wi-Fi 或熱點裡傳，不經過網際網路）");
        give.setTextSize(16);
        give.setChecked(settings.guide());
        give.setOnCheckedChangeListener((v, on) -> settings.guide(on));
        list.addView(give);
        CheckBox cluster = new CheckBox(this);
        cluster.setText("C4 地圖導航顯示在儀表（車機要有 c4tbt）");
        cluster.setTextSize(16);
        cluster.setChecked(settings.relay());
        cluster.setOnCheckedChangeListener((v, on) -> {
            settings.relay(on);
            GuideService.changed();
        });
        list.addView(cluster);
        button("開啟讀取通知的權限", v -> open(new Intent(android.provider.Settings.ACTION_NOTIFICATION_LISTENER_SETTINGS)));
        button("權限是灰色的？到這裡按右上角 ⋮，允許受限制的設定", v -> open(new Intent(
            android.provider.Settings.ACTION_APPLICATION_DETAILS_SETTINGS, Uri.parse("package:" + getPackageName()))));
        Button save = button("把測試紀錄存成檔案（下載資料夾）", null);
        save.setOnClickListener(v -> {
            save.setEnabled(false);
            new Thread(() -> {
                String said;
                try {
                    String name = GuideService.save(this);
                    said = name == null ? "還沒有紀錄，先用 Google Maps 導航一下" : "已存到下載：" + name;
                } catch (IOException | org.json.JSONException | RuntimeException e) {
                    said = "存不了：" + e.getMessage();
                }
                String text = said;
                runOnUiThread(() -> {
                    save.setEnabled(true);
                    Toast.makeText(this, text, Toast.LENGTH_LONG).show();
                });
            }).start();
        });
    }

    @Override protected void onResume() {
        super.onResume();
        if (guide != null) guide.post(refresh);
    }

    private final Runnable refresh = new Runnable() {
        @Override public void run() {
            guide.setText(GuideService.status(SettingsActivity.this));
            guide.postDelayed(this, 1000);
        }
    };

    private void test(Button test, TextView result) {
        settings.address(address.getText().toString().trim().replaceFirst("^https?://", "").replaceFirst("[:/].*$", ""));
        test.setEnabled(false);
        result.setText("正在找 C4…");
        new Thread(() -> {
            String found = Finder.find(settings);
            runOnUiThread(() -> {
                test.setEnabled(true);
                result.setText(found == null ? "找不到 C4。請確認 C4 已開機，而且和這台裝置在同一個 Wi-Fi 或熱點。" : "找到了：" + found);
            });
        }).start();
    }

    private void lookForUpdate(Button button) {
        long now = number();
        new Thread(() -> {
            try {
                Update found = Update.find(now);
                if (found == null) return;
                runOnUiThread(() -> {
                    button.setText("有新版（第 " + found.version + " 版），按這裡下載");
                    button.setOnClickListener(v -> open(new Intent(Intent.ACTION_VIEW, Uri.parse(found.link))));
                    button.setVisibility(View.VISIBLE);
                });
            } catch (IOException | RuntimeException e) {
                // 沒有網路就不提示
            }
        }).start();
    }

    private String info() {
        String auto = version(ANDROID_AUTO);
        PackageInfo web = WebView.getCurrentWebViewPackage();
        String engine = web == null || web.versionName == null ? "沒有" : web.versionName, major = engine.split("\\.")[0];
        boolean old = !major.matches("\\d+") || Integer.parseInt(major) < 90;
        return "C4 座艙 第 " + number() + " 版\n" + Build.MANUFACTURER + " " + Build.MODEL + "，Android " + Build.VERSION.RELEASE
            + "\nWebView " + engine + (old ? "（太舊，請更新 Android System WebView，地圖才會正常）" : "")
            + "\nAndroid Auto " + (auto == null ? "沒有安裝" : auto)
            + (Build.VERSION.SDK_INT >= 35 ? "" : "（車機畫面需要 Android 15 以上）");
    }

    @SuppressWarnings("deprecation")
    private long number() {
        try { return getPackageManager().getPackageInfo(getPackageName(), 0).versionCode; }
        catch (PackageManager.NameNotFoundException e) { return 0; }
    }

    private String version(String name) {
        try { return getPackageManager().getPackageInfo(name, 0).versionName; }
        catch (PackageManager.NameNotFoundException e) { return null; }
    }

    private void open(Intent intent) {
        try { startActivity(intent); }
        catch (ActivityNotFoundException e) { Toast.makeText(this, "這台裝置沒有能打開它的 App", Toast.LENGTH_LONG).show(); }
    }

    private static int index(int zoom) {
        for (int i = 0; i < ZOOMS.length; i++) if (ZOOMS[i] == zoom) return i;
        return 3;
    }

    private Button button(String text, View.OnClickListener action) {
        Button view = new Button(this);
        view.setText(text);
        view.setOnClickListener(action);
        list.addView(view);
        return view;
    }

    private void label(String text) {
        TextView view = new TextView(this);
        view.setText(text);
        view.setTextSize(16);
        list.addView(view);
    }

    private Spinner choices(String[] names, int chosen) {
        Spinner view = new Spinner(this);
        view.setAdapter(new ArrayAdapter<>(this, android.R.layout.simple_spinner_dropdown_item, names));
        view.setSelection(chosen);
        list.addView(view);
        return view;
    }
}
