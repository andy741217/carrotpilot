package tw.c4map.auto;

import android.os.Handler;
import android.os.Looper;
import android.os.SystemClock;
import android.view.InputDevice;
import android.view.MotionEvent;
import android.view.View;

/**
 * Android Auto 只告訴 App「捲了多少、縮放多少、點哪裡」，不給真正的觸控。
 * 這裡把它們還原成手指動作，網頁原本的手勢就能照用。
 */
final class Finger {
    private static final long LIFT = 180;  // 這麼久沒有新動作就當作放開
    private final Handler main = new Handler(Looper.getMainLooper());
    private final Runnable lift = this::up;
    private final View view;
    private int fingers;
    private float x, y, half;
    private long start;

    Finger(View view) { this.view = view; }

    void tap(float px, float py) {
        up();
        x = px; y = py; half = 0;
        press(1);
        up();
    }

    void drag(float dx, float dy) {
        float w = view.getWidth(), h = view.getHeight();
        if (w <= 0 || h <= 0) return;
        // dx、dy 是上一點減這一點；手指快出畫面就回中間重新按
        if (fingers != 1 || out(x - dx, w) || out(y - dy, h)) {
            up();
            x = w / 2; y = h * .45f; half = 0;
            press(1);
        }
        x = clamp(x - dx, w); y = clamp(y - dy, h);
        send(MotionEvent.ACTION_MOVE);
        wait_();
    }

    void pinch(float factor) {
        float w = view.getWidth(), h = view.getHeight();
        if (w <= 0 || h <= 0 || !(factor > 0) || Float.isInfinite(factor)) return;
        factor = Math.max(.5f, Math.min(2f, factor));
        float low = w * .04f, high = w * .4f;
        if (fingers != 2 || half * factor < low || half * factor > high) {
            up();
            x = w / 2; y = h * .45f; half = w * .15f;
            press(2);
        }
        half *= factor;
        send(MotionEvent.ACTION_MOVE);
        wait_();
    }

    void up() {
        main.removeCallbacks(lift);
        if (fingers == 2) {
            send(MotionEvent.ACTION_POINTER_UP | 1 << MotionEvent.ACTION_POINTER_INDEX_SHIFT);
            fingers = 1;
        }
        if (fingers == 1) send(MotionEvent.ACTION_UP);
        fingers = 0;
    }

    private void press(int count) {
        start = SystemClock.uptimeMillis();
        fingers = 1;
        send(MotionEvent.ACTION_DOWN);
        if (count == 2) {
            fingers = 2;
            send(MotionEvent.ACTION_POINTER_DOWN | 1 << MotionEvent.ACTION_POINTER_INDEX_SHIFT);
        }
    }

    private void wait_() {
        main.removeCallbacks(lift);
        main.postDelayed(lift, LIFT);
    }

    private void send(int action) {
        MotionEvent.PointerProperties[] ids = new MotionEvent.PointerProperties[fingers];
        MotionEvent.PointerCoords[] at = new MotionEvent.PointerCoords[fingers];
        for (int i = 0; i < fingers; i++) {
            ids[i] = new MotionEvent.PointerProperties();
            ids[i].id = i;
            ids[i].toolType = MotionEvent.TOOL_TYPE_FINGER;
            at[i] = new MotionEvent.PointerCoords();
            at[i].x = i == 0 ? x - half : x + half;
            at[i].y = y;
            at[i].pressure = 1;
            at[i].size = 1;
        }
        MotionEvent event = MotionEvent.obtain(start, SystemClock.uptimeMillis(), action, fingers, ids, at,
            0, 0, 1, 1, 0, 0, InputDevice.SOURCE_TOUCHSCREEN, 0);
        view.dispatchTouchEvent(event);
        event.recycle();
    }

    private static boolean out(float at, float size) { return at < size * .05f || at > size * .95f; }
    private static float clamp(float at, float size) { return Math.max(size * .05f, Math.min(size * .95f, at)); }
}
