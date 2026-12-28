package tw.c4map.auto;

import android.content.Intent;

import androidx.annotation.NonNull;
import androidx.car.app.AppManager;
import androidx.car.app.CarAppService;
import androidx.car.app.CarContext;
import androidx.car.app.Screen;
import androidx.car.app.Session;
import androidx.car.app.model.Action;
import androidx.car.app.model.ActionStrip;
import androidx.car.app.model.CarIcon;
import androidx.car.app.model.Template;
import androidx.car.app.navigation.model.NavigationTemplate;
import androidx.car.app.validation.HostValidator;
import androidx.core.graphics.drawable.IconCompat;
import androidx.lifecycle.DefaultLifecycleObserver;
import androidx.lifecycle.LifecycleOwner;

/** Android Auto 從這裡進來。 */
public final class MapCarService extends CarAppService {
    @NonNull @Override public HostValidator createHostValidator() { return HostValidator.ALLOW_ALL_HOSTS_VALIDATOR; }

    @NonNull @Override public Session onCreateSession() {
        return new Session() {
            @NonNull @Override public Screen onCreateScreen(@NonNull Intent intent) {
                CarSurface surface = new CarSurface(getCarContext());
                getCarContext().getCarService(AppManager.class).setSurfaceCallback(surface);
                getLifecycle().addObserver(new DefaultLifecycleObserver() {
                    @Override public void onDestroy(@NonNull LifecycleOwner owner) { surface.close(); }
                });
                return new MapScreen(getCarContext(), surface);
            }
        };
    }

    private static final class MapScreen extends Screen {
        private final CarSurface surface;

        MapScreen(CarContext context, CarSurface surface) { super(context); this.surface = surface; }

        @NonNull @Override public Template onGetTemplate() {
            ActionStrip top = new ActionStrip.Builder()
                .addAction(new Action.Builder().setTitle("換畫面")
                    .setOnClickListener(() -> { if (surface.page() != null) surface.page().toggle(); }).build())
                .addAction(new Action.Builder().setTitle("重連")
                    .setOnClickListener(() -> { if (surface.page() != null) surface.page().connect(); }).build())
                .build();
            // 一定要有 PAN，車機才會把拖曳和縮放交給 App
            ActionStrip side = new ActionStrip.Builder()
                .addAction(Action.PAN)
                .addAction(icon(R.drawable.ic_plus, 1.3f))
                .addAction(icon(R.drawable.ic_minus, 1 / 1.3f))
                .build();
            return new NavigationTemplate.Builder().setActionStrip(top).setMapActionStrip(side).build();
        }

        private Action icon(int drawable, float factor) {
            return new Action.Builder()
                .setIcon(new CarIcon.Builder(IconCompat.createWithResource(getCarContext(), drawable)).build())
                .setOnClickListener(() -> surface.zoom(factor)).build();
        }
    }
}
