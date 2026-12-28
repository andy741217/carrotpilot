package tw.c4map.auto;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.net.HttpURLConnection;
import java.net.Inet4Address;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.net.InterfaceAddress;
import java.net.NetworkInterface;
import java.net.Proxy;
import java.net.Socket;
import java.net.URL;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Set;
import java.util.concurrent.ExecutorCompletionService;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/** 找出 C4：先試填好的位址，再試上次的，最後掃手機所在的區網（熱點也算）。會擋住執行緒，不要在主執行緒呼叫。 */
final class Finder {
    static final int PORT = 8099;

    private Finder() {}

    /** 傳回 "192.168.1.108" 這種位址，找不到就是 null。 */
    static String find(Settings settings) {
        String typed = settings.address();
        if (!typed.isEmpty()) return isC4(typed) ? typed : null;
        String last = settings.last();
        if (!last.isEmpty() && isC4(last)) return last;
        String found = scan();
        if (found != null) settings.last(found);
        return found;
    }

    /** 8099 上回答 /config 而且內容像我們的頁面，才算是 C4。 */
    static boolean isC4(String host) {
        HttpURLConnection connection = null;
        try {
            connection = (HttpURLConnection) new URL("http://" + host + ":" + PORT + "/config").openConnection(Proxy.NO_PROXY);
            connection.setConnectTimeout(1500);
            connection.setReadTimeout(3000);
            connection.setInstanceFollowRedirects(false);
            if (connection.getResponseCode() != 200) return false;
            ByteArrayOutputStream body = new ByteArrayOutputStream();
            try (InputStream in = connection.getInputStream()) {
                byte[] part = new byte[4096];
                for (int n; body.size() < 1 << 18 && (n = in.read(part)) > 0; ) body.write(part, 0, n);
            }
            String text = new String(body.toByteArray(), StandardCharsets.UTF_8);
            return text.contains("\"places\"") && text.contains("\"trip\"");
        } catch (IOException | RuntimeException e) {
            return false;
        } finally {
            if (connection != null) connection.disconnect();
        }
    }

    private static String scan() {
        List<String> hosts = neighbours();
        if (hosts.isEmpty()) return null;
        ExecutorService pool = Executors.newFixedThreadPool(48);
        try {
            ExecutorCompletionService<String> work = new ExecutorCompletionService<>(pool);
            for (String host : hosts) work.submit(() -> open(host) && isC4(host) ? host : null);
            for (int i = 0; i < hosts.size(); i++) {
                String found = work.take().get();
                if (found != null) return found;
            }
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        } catch (Exception e) {
            return null;
        } finally {
            pool.shutdownNow();
        }
        return null;
    }

    private static boolean open(String host) {
        try (Socket socket = new Socket()) {
            socket.connect(new InetSocketAddress(host, PORT), 700);
            return true;
        } catch (IOException e) {
            return false;
        }
    }

    /** 手機自己所在的 /24，跳過行動網路和 VPN。 */
    private static List<String> neighbours() {
        Set<String> hosts = new LinkedHashSet<>();
        try {
            for (NetworkInterface net : Collections.list(NetworkInterface.getNetworkInterfaces())) {
                if (!net.isUp() || net.isLoopback() || net.isPointToPoint()) continue;
                if (net.getName().matches("(rmnet|r_rmnet|ccmni|pdp|tun|ppp|clat|v4-|dummy|ipsec).*")) continue;
                for (InterfaceAddress entry : net.getInterfaceAddresses()) {
                    InetAddress address = entry.getAddress();
                    if (!(address instanceof Inet4Address) || !address.isSiteLocalAddress()) continue;
                    String own = address.getHostAddress(), base = own.substring(0, own.lastIndexOf('.') + 1);
                    for (int i = 1; i < 255; i++) if (!own.equals(base + i)) hosts.add(base + i);
                }
            }
        } catch (IOException e) {
            return new ArrayList<>();
        }
        return new ArrayList<>(hosts);
    }
}
