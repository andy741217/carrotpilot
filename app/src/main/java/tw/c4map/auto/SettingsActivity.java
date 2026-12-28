package tw.c4map.auto;

import android.app.Activity;
import android.content.Intent;
import android.os.Bundle;
import android.text.InputType;
import android.widget.ArrayAdapter;
import android.widget.Button;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.Spinner;
import android.widget.TextView;

/** 在車機上直接顯示地圖。在手機上是設定：C4 位址、放大比例、先開哪一頁，還有連線測試。 */
public final class SettingsActivity extends Activity {
    private static final int[] ZOOMS = {75, 100, 125, 150, 175, 200};
    private static final String ANDROID_AUTO = "com.google.android.projection.gearhead";
    private Settings settings;
    private EditText address;
    private Spinner zoom, page;
    private MapPage map;  // 只有開在車機上才有

    @Override protected void onCreate(Bundle state) {
        super.onCreate(state);
        android.view.Display display = getSystemService(android.view.WindowManager.class).getDefaultDisplay();
        if (display.getDisplayId() != android.view.Display.DEFAULT_DISPLAY) {
            map = ParkedActivity.show(this);
            return;
        }
        settings = new Settings(this);
        int gap = Math.round(20 * getResources().getDisplayMetrics().density);
        LinearLayout list = new LinearLayout(this);
        list.setOrientation(LinearLayout.VERTICAL);
        list.setPadding(gap, gap, gap, gap);

        int version = android.os.Build.VERSION.SDK_INT;
        label(list, "這支手機是 Android " + android.os.Build.VERSION.RELEASE
            + (version >= 35 ? "，可以用停車版" : "，停車版需要 Android 15 以上")
            + "\nAndroid Auto " + version(ANDROID_AUTO) + "\n本 App 第 " + ownVersion() + " 版\n");
        label(list, "C4 位址（空白就自動找）");
        address = new EditText(this);
        address.setHint("例如 192.168.1.108");
        address.setInputType(InputType.TYPE_CLASS_TEXT | InputType.TYPE_TEXT_VARIATION_URI);
        address.setSingleLine();
        address.setText(settings.address());
        list.addView(address);

        label(list, "車機上的大小（下次打開時生效）");
        String[] names = new String[ZOOMS.length];
        int chosen = 2;
        for (int i = 0; i < ZOOMS.length; i++) {
            names[i] = ZOOMS[i] + "%";
            if (ZOOMS[i] == settings.zoom()) chosen = i;
        }
        zoom = choices(list, names, chosen);

        label(list, "先開哪一頁");
        page = choices(list, new String[]{"地圖", "tesla view"}, "/tesla".equals(settings.page()) ? 1 : 0);

        TextView result = new TextView(this);
        Button test = new Button(this);
        test.setText("測試連線");
        test.setOnClickListener(v -> {
            save();
            test.setEnabled(false);
            result.setText("正在找 C4…");
            new Thread(() -> {
                String found = Finder.find(settings);
                runOnUiThread(() -> {
                    test.setEnabled(true);
                    result.setText(found == null ? "找不到 C4。請確認 C4 已開機，而且連上這支手機的熱點或同一個 Wi-Fi。"
                        : "找到了：" + found);
                });
            }).start();
        });
        list.addView(test);
        Button preview = new Button(this);
        preview.setText("在手機上看");
        preview.setOnClickListener(v -> { save(); startActivity(new Intent(this, ParkedActivity.class)); });
        list.addView(preview);
        Button auto = new Button(this);
        auto.setText("車機找不到？到這裡強制停止 Android Auto");
        auto.setOnClickListener(v -> startActivity(new Intent(android.provider.Settings.ACTION_APPLICATION_DETAILS_SETTINGS,
            android.net.Uri.parse("package:" + ANDROID_AUTO))));
        list.addView(auto);
        result.setTextSize(16);
        list.addView(result);

        ScrollView scroll = new ScrollView(this);
        scroll.setFitsSystemWindows(true);
        scroll.addView(list);
        setContentView(scroll);
    }

    /** 在車機或預覽裡換過畫面的話，這裡跟著改。 */
    @Override protected void onResume() { super.onResume(); if (map == null) page.setSelection("/tesla".equals(settings.page()) ? 1 : 0); }

    @Override protected void onPause() { if (map == null) save(); super.onPause(); }

    @Override protected void onDestroy() { if (map != null) map.close(); super.onDestroy(); }

    private String ownVersion() {
        try { return String.valueOf(getPackageManager().getPackageInfo(getPackageName(), 0).getLongVersionCode()); }
        catch (android.content.pm.PackageManager.NameNotFoundException e) { return "?"; }
    }
    private String version(String name) {
        try { return getPackageManager().getPackageInfo(name, 0).versionName; }
        catch (android.content.pm.PackageManager.NameNotFoundException e) { return "沒有安裝"; }
    }

    private void save() {
        settings.address(address.getText().toString().replaceFirst("^https?://", "").replaceFirst("[:/].*$", ""));
        settings.zoom(ZOOMS[zoom.getSelectedItemPosition()]);
        settings.page(page.getSelectedItemPosition() == 1 ? "/tesla" : "/");
    }

    private void label(LinearLayout list, String text) {
        TextView view = new TextView(this);
        view.setText(text);
        view.setTextSize(16);
        list.addView(view);
    }

    private Spinner choices(LinearLayout list, String[] names, int chosen) {
        Spinner view = new Spinner(this);
        view.setAdapter(new ArrayAdapter<>(this, android.R.layout.simple_spinner_dropdown_item, names));
        view.setSelection(chosen);
        list.addView(view);
        return view;
    }
}
