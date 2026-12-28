package tw.c4map.auto;

import android.app.Presentation;
import android.content.Context;
import android.graphics.Rect;
import android.hardware.display.DisplayManager;
import android.hardware.display.VirtualDisplay;

import androidx.annotation.NonNull;
import androidx.car.app.SurfaceCallback;
import androidx.car.app.SurfaceContainer;

/** 把網頁畫到 Android Auto 給的畫布上。 */
final class CarSurface implements SurfaceCallback {
    private final Context context;
    private VirtualDisplay display;
    private Presentation window;
    private MapPage page;
    private Finger finger;
    private Rect free;
    private int width, height;

    CarSurface(Context context) { this.context = context; }

    MapPage page() { return page; }
    void zoom(float factor) { if (finger != null) finger.pinch(factor); }

    @Override public void onSurfaceAvailable(@NonNull SurfaceContainer container) {
        close();
        if (container.getSurface() == null || container.getWidth() <= 0 || container.getHeight() <= 0) return;
        width = container.getWidth();
        height = container.getHeight();
        int dpi = Math.max(80, container.getDpi() * new Settings(context).zoom() / 100);
        display = context.getSystemService(DisplayManager.class)
            .createVirtualDisplay("c4map", width, height, dpi, container.getSurface(), 0);
        window = new Presentation(context, display.getDisplay(), android.R.style.Theme_Material_NoActionBar);
        page = new MapPage(window.getContext());
        finger = new Finger(page);
        window.setContentView(page);
        window.show();
        inset();
    }

    @Override public void onSurfaceDestroyed(@NonNull SurfaceContainer container) { close(); }

    @Override public void onStableAreaChanged(@NonNull Rect area) { free = new Rect(area); inset(); }

    /** 讓頁面的字和按鈕避開車機自己的按鈕；範圍怪怪的就最多讓三成。 */
    private void inset() {
        if (page == null || free == null || free.isEmpty()) return;
        page.inset(limit(free.left, width), limit(free.top, height),
            limit(width - free.right, width), limit(height - free.bottom, height));
    }

    private static int limit(int value, int size) { return Math.max(0, Math.min(value, size * 3 / 10)); }

    @Override public void onScroll(float dx, float dy) { if (finger != null) finger.drag(dx, dy); }
    @Override public void onScale(float fx, float fy, float factor) { if (finger != null) finger.pinch(factor); }
    @Override public void onClick(float x, float y) { if (finger != null) finger.tap(x, y); }

    void close() {
        if (finger != null) finger.up();
        if (page != null) page.close();
        if (window != null) window.dismiss();
        if (display != null) display.release();
        finger = null; page = null; window = null; display = null;
    }
}
