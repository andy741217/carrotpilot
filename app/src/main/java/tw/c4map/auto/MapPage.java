package tw.c4map.auto;

import android.annotation.SuppressLint;
import android.content.Context;
import android.graphics.Color;
import android.graphics.Rect;
import android.net.Uri;
import android.net.wifi.WifiManager;
import android.os.Build;
import android.os.Handler;
import android.os.Looper;
import android.view.Gravity;
import android.webkit.RenderProcessGoneDetail;
import android.webkit.WebResourceError;
import android.webkit.WebResourceRequest;
import android.webkit.WebSettings;
import android.webkit.WebView;
import android.webkit.WebViewClient;
import android.widget.Button;
import android.widget.FrameLayout;
import android.widget.LinearLayout;
import android.widget.TextView;

import java.util.Locale;

/** C4 的網頁加上「找 C4 → 開頁面 → 斷線重試」。所有裝置共用。 */
@SuppressLint({"SetJavaScriptEnabled", "ViewConstructor"})
final class MapPage extends FrameLayout {
    private static final long RETRY = 3000, WATCH = 4000;
    private static final double SILENT = 12000;  // 毫秒，頁面自己重連也救不回來，C4 可能換了位址
    /**
     * 調整 C4 的頁面：邊距避開瀏海和車機按鈕、照設定放大，
     * 「全螢幕」鈕在 App 裡用不到，自己的螢幕上改成「設定」，車機上藏起來。
     */
    private static final String FIT =
        "((l,t,r,b,w,z,car)=>{for(const s of document.querySelectorAll('style'))if(s.textContent.includes('env(safe-area'))" +
        "s.textContent=s.textContent.replace(/env\\(safe-area-inset-(\\w+)\\)/g,'var(--car-$1,0px)');" +
        "const d=document.documentElement.style;d.setProperty('--car-left',l+'px');d.setProperty('--car-top',t+'px');" +
        "d.setProperty('--car-right',r+'px');d.setProperty('--car-bottom',b+'px');" +
        "const m=document.querySelector('meta[name=viewport]');if(m)m.content='width='+w+',initial-scale='+z+',minimum-scale='+z+',maximum-scale='+z+',viewport-fit=cover';" +
        "let h=document.getElementById('app-css');if(!h){h=document.createElement('style');h.id='app-css';document.head.append(h)}" +
        "h.textContent=car?'#full{display:none!important}':'#full{width:auto!important;padding:0 12px!important;font-size:15px!important}#full::before{content:none!important}';" +
        "const f=document.getElementById('full');if(f&&!car){f.hidden=false;f.textContent='設定';f.onclick=()=>{location.href='c4app://settings'}}" +
        "dispatchEvent(new Event('resize'))})(%d,%d,%d,%d,%d,%s,%b)";

    interface Host { void openSettings(); }

    private final Handler main = new Handler(Looper.getMainLooper());
    private final Settings settings;
    private final TextView message;
    private final LinearLayout cover;
    private final Button setup;
    private final Host owner;
    private boolean car;
    private final Rect inset = new Rect();
    private WebView web;
    private String host;
    private boolean failed, closed;
    private int attempt;
    private WifiManager.WifiLock wifi;

    /** car：開在車機上；owner：誰負責打開設定（沒有就給 null）。 */
    MapPage(Context context, boolean car, Host owner) {
        super(context);
        this.car = car;
        this.owner = owner;
        settings = new Settings(context);
        setBackgroundColor(Color.BLACK);
        message = new TextView(context);
        message.setTextColor(Color.WHITE);
        message.setTextSize(22);
        message.setGravity(Gravity.CENTER);
        setup = new Button(context);
        setup.setText("設定");
        setup.setOnClickListener(v -> { if (owner != null) owner.openSettings(); });
        setup.setVisibility(car || owner == null ? GONE : VISIBLE);
        cover = new LinearLayout(context);
        cover.setOrientation(LinearLayout.VERTICAL);
        cover.setGravity(Gravity.CENTER);
        cover.setBackgroundColor(Color.BLACK);
        cover.addView(message);
        cover.addView(setup, new LinearLayout.LayoutParams(LayoutParams.WRAP_CONTENT, LayoutParams.WRAP_CONTENT));
        addView(cover, new LayoutParams(LayoutParams.MATCH_PARENT, LayoutParams.MATCH_PARENT));
        stayAwake();
        connect();
    }

    /** 同一個畫面被搬到車機或搬回來。 */
    void car(boolean now) {
        if (car == now) return;
        car = now;
        setup.setVisibility(car || owner == null ? GONE : VISIBLE);
        fit();
    }

    @Override protected void onSizeChanged(int w, int h, int oldW, int oldH) {
        super.onSizeChanged(w, h, oldW, oldH);
        post(this::fit);
    }

    /** Wi-Fi 省電會讓資料晚好幾秒才到，看地圖時先關掉。沒有也能用。 */
    private void stayAwake() {
        try {
            WifiManager manager = getContext().getApplicationContext().getSystemService(WifiManager.class);
            if (manager == null) return;
            wifi = manager.createWifiLock(Build.VERSION.SDK_INT >= 29 ? WifiManager.WIFI_MODE_FULL_LOW_LATENCY : WifiManager.WIFI_MODE_FULL_HIGH_PERF, "c4map");
            wifi.setReferenceCounted(false);
            wifi.acquire();
        } catch (RuntimeException e) {
            wifi = null;
        }
    }

    /** 頁面太久沒有收到資料就從頭找 C4。舊版的 C4 頁面沒有 c4age，那就不管。 */
    private void watch() {
        if (closed || web == null || failed) return;
        int mine = attempt;
        web.evaluateJavascript("window.c4age?window.c4age():0", said -> {
            if (closed || mine != attempt) return;
            double silent;
            try { silent = Double.parseDouble(said); } catch (RuntimeException e) { silent = 0; }
            if (silent > SILENT) connect();
        });
        main.postDelayed(this::watch, WATCH);
    }

    /** 從頭找一次 C4 再開頁面。 */
    void connect() {
        if (closed) return;
        main.removeCallbacksAndMessages(null);
        int mine = ++attempt;
        say("正在找 C4…");
        new Thread(() -> {
            String found = Finder.find(settings);
            main.post(() -> {
                if (closed || mine != attempt) return;
                if (found == null) {
                    say("找不到 C4\n請確認 C4 已連上這支手機的熱點或同一個 Wi-Fi");
                    main.postDelayed(this::connect, RETRY);
                } else {
                    host = found;
                    load();
                }
            });
        }, "find-c4").start();
    }

    /** 在地圖和 tesla view 之間切換。 */
    void toggle() {
        String now = web == null || web.getUrl() == null ? settings.page() : Uri.parse(web.getUrl()).getPath();
        settings.page("/tesla".equals(now) ? "/" : "/tesla");
        if (host == null) connect(); else load();
    }

    private void load() {
        if (web == null) {
            web = new WebView(getContext());
            web.setBackgroundColor(Color.BLACK);
            WebSettings options = web.getSettings();
            options.setJavaScriptEnabled(true);
            options.setDomStorageEnabled(true);
            options.setAllowFileAccess(false);
            options.setTextZoom(100);
            options.setUseWideViewPort(true);  // 放大比例要靠它才會生效
            web.setWebViewClient(new Client());
            addView(web, 0, new LayoutParams(LayoutParams.MATCH_PARENT, LayoutParams.MATCH_PARENT));
        }
        failed = false;
        web.loadUrl("http://" + host + ":" + Finder.PORT + settings.page());
    }

    private void say(String text) {
        message.setText(text);
        cover.setVisibility(VISIBLE);
    }

    /** 四邊被車機按鈕蓋住的寬度（像素）。 */
    void inset(int left, int top, int right, int bottom) {
        inset.set(left, top, right, bottom);
        fit();
    }

    private void fit() {
        if (web == null || getWidth() == 0 || cover.getVisibility() == VISIBLE) return;
        float zoom = settings.zoom(car) / 100f, d = getResources().getDisplayMetrics().density * zoom;
        web.evaluateJavascript(String.format(Locale.ROOT, FIT, Math.round(inset.left / d), Math.round(inset.top / d),
            Math.round(inset.right / d), Math.round(inset.bottom / d), Math.round(getWidth() / d),
            String.format(Locale.ROOT, "%.2f", zoom), car), null);
    }

    void close() {
        closed = true;
        main.removeCallbacksAndMessages(null);
        dropWeb();
        if (wifi != null && wifi.isHeld()) wifi.release();
    }

    private void dropWeb() {
        if (web == null) return;
        removeView(web);
        web.destroy();
        web = null;
    }

    private final class Client extends WebViewClient {
        /** 只留在 C4 自己的頁面。 */
        @Override public boolean shouldOverrideUrlLoading(WebView view, WebResourceRequest request) {
            if ("c4app".equals(request.getUrl().getScheme())) {
                if (owner != null) owner.openSettings();
                return true;
            }
            return request.isForMainFrame() && !(host != null && host.equals(request.getUrl().getHost()));
        }

        @Override public void onReceivedError(WebView view, WebResourceRequest request, WebResourceError error) {
            if (!request.isForMainFrame()) return;
            failed = true;
            say("C4 沒有回應，重新連線中…");
            main.postDelayed(MapPage.this::connect, RETRY);
        }

        @Override public void onPageFinished(WebView view, String url) {
            if (failed || closed) return;
            cover.setVisibility(GONE);
            fit();
            main.removeCallbacksAndMessages(null);
            main.postDelayed(MapPage.this::watch, WATCH);
        }

        /** 網頁程序被系統收掉時重開，不然整個 App 會跟著關。 */
        @Override public boolean onRenderProcessGone(WebView view, RenderProcessGoneDetail detail) {
            dropWeb();
            if (!closed) connect();
            return true;
        }
    }
}
