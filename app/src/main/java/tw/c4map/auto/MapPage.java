package tw.c4map.auto;

import android.annotation.SuppressLint;
import android.content.Context;
import android.graphics.Color;
import android.graphics.Rect;
import android.net.Uri;
import android.os.Handler;
import android.os.Looper;
import android.view.Gravity;
import android.webkit.RenderProcessGoneDetail;
import android.webkit.WebResourceError;
import android.webkit.WebResourceRequest;
import android.webkit.WebSettings;
import android.webkit.WebView;
import android.webkit.WebViewClient;
import android.widget.FrameLayout;
import android.widget.TextView;

/** C4 的網頁加上「找 C4 → 開頁面 → 斷線重試」。車機和停車版共用。 */
@SuppressLint({"SetJavaScriptEnabled", "ViewConstructor"})
final class MapPage extends FrameLayout {
    private static final long RETRY = 3000;
    /** 頁面的邊距原本看手機的瀏海，改成看車機按鈕佔掉的範圍。 */
    private static final String INSETS =
        "(()=>{for(const s of document.querySelectorAll('style'))if(s.textContent.includes('env(safe-area'))" +
        "s.textContent=s.textContent.replace(/env\\(safe-area-inset-(\\w+)\\)/g,'var(--car-$1,0px)');" +
        "const r=document.documentElement.style;r.setProperty('--car-left','%dpx');r.setProperty('--car-top','%dpx');" +
        "r.setProperty('--car-right','%dpx');r.setProperty('--car-bottom','%dpx');" +
        "let h=document.getElementById('car-css');if(!h){h=document.createElement('style');h.id='car-css';" +
        "h.textContent='#full{display:none!important}';document.head.append(h)}dispatchEvent(new Event('resize'))})()";

    private final Handler main = new Handler(Looper.getMainLooper());
    private final Settings settings;
    private final TextView message;
    private final Rect inset = new Rect();
    private WebView web;
    private String host;
    private boolean failed, closed;
    private int attempt;

    MapPage(Context context) {
        super(context);
        settings = new Settings(context);
        setBackgroundColor(Color.BLACK);
        message = new TextView(context);
        message.setTextColor(Color.WHITE);
        message.setBackgroundColor(Color.BLACK);
        message.setTextSize(22);
        message.setGravity(Gravity.CENTER);
        addView(message, new LayoutParams(LayoutParams.MATCH_PARENT, LayoutParams.MATCH_PARENT));
        connect();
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
            web.setWebViewClient(new Client());
            addView(web, 0, new LayoutParams(LayoutParams.MATCH_PARENT, LayoutParams.MATCH_PARENT));
        }
        failed = false;
        web.loadUrl("http://" + host + ":" + Finder.PORT + settings.page());
    }

    private void say(String text) {
        message.setText(text);
        message.setVisibility(VISIBLE);
    }

    /** 四邊被車機按鈕蓋住的寬度（像素）。 */
    void inset(int left, int top, int right, int bottom) {
        inset.set(left, top, right, bottom);
        applyInset();
    }

    private void applyInset() {
        if (web == null) return;
        float d = getResources().getDisplayMetrics().density;
        web.evaluateJavascript(String.format(java.util.Locale.ROOT, INSETS, Math.round(inset.left / d),
            Math.round(inset.top / d), Math.round(inset.right / d), Math.round(inset.bottom / d)), null);
    }

    void close() {
        closed = true;
        main.removeCallbacksAndMessages(null);
        dropWeb();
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
            applyInset();
            message.setVisibility(GONE);
        }

        /** 網頁程序被系統收掉時重開，不然整個 App 會跟著關。 */
        @Override public boolean onRenderProcessGone(WebView view, RenderProcessGoneDetail detail) {
            dropWeb();
            if (!closed) connect();
            return true;
        }
    }
}
