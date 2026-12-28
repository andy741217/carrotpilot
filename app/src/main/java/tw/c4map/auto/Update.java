package tw.c4map.auto;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.nio.charset.StandardCharsets;

/** 看 GitHub 有沒有新的正式版。標成 pre-release 的是測試版，不會通知使用者。 */
final class Update {
    private static final String LIST = "https://api.github.com/repos/andy741217/carrotpilot/releases?per_page=50";
    private static final String TAG = "c4map-auto-";
    final long version;
    final String link;

    private Update(long version, String link) { this.version = version; this.link = link; }

    /** 比 own 新的最新正式版，沒有就是 null。會擋住執行緒。 */
    static Update find(long own) throws IOException {
        HttpURLConnection connection = (HttpURLConnection) new URL(LIST).openConnection();
        try {
            connection.setConnectTimeout(8000);
            connection.setReadTimeout(8000);
            connection.setRequestProperty("Accept", "application/vnd.github+json");
            if (connection.getResponseCode() != 200) throw new IOException("GitHub " + connection.getResponseCode());
            ByteArrayOutputStream body = new ByteArrayOutputStream();
            try (InputStream in = connection.getInputStream()) {
                byte[] part = new byte[8192];
                for (int n; body.size() < 1 << 22 && (n = in.read(part)) > 0; ) body.write(part, 0, n);
            }
            return pick(new String(body.toByteArray(), StandardCharsets.UTF_8), own);
        } catch (JSONException e) {
            throw new IOException(e);
        } finally {
            connection.disconnect();
        }
    }

    private static Update pick(String json, long own) throws JSONException {
        Update best = null;
        JSONArray list = new JSONArray(json);
        for (int i = 0; i < list.length(); i++) {
            JSONObject one = list.getJSONObject(i);
            String tag = one.getString("tag_name");
            if (one.getBoolean("prerelease") || one.getBoolean("draft") || !tag.matches(TAG + "\\d{1,9}")) continue;
            long version = Long.parseLong(tag.substring(TAG.length()));
            if (version > own && (best == null || version > best.version)) best = new Update(version, one.getString("html_url"));
        }
        return best;
    }
}
