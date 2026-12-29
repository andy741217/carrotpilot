package tw.c4map.auto;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.net.InetSocketAddress;
import java.net.Proxy;
import java.net.Socket;
import java.nio.charset.StandardCharsets;

/** 用一條新的連線把 JSON 一次送出去，失敗時說得出斷在哪一步。HttpURLConnection 在一支手機上得到 Connection reset，原因不明。 */
final class Post {
    private Post() {}

    /** 傳回 C4 回答的內容，不是 200 就丟出 IOException。 */
    static String json(String host, int port, String path, String text) throws IOException {
        byte[] body = text.getBytes(StandardCharsets.UTF_8);
        ByteArrayOutputStream all = new ByteArrayOutputStream();
        all.write(("POST " + path + " HTTP/1.1\r\nHost: " + host + ":" + port + "\r\nContent-Type: application/json\r\nContent-Length: " + body.length
            + "\r\nConnection: close\r\n\r\n").getBytes(StandardCharsets.US_ASCII));
        all.write(body);
        ByteArrayOutputStream answer = new ByteArrayOutputStream();
        try (Socket socket = new Socket(Proxy.NO_PROXY)) {
            String step = "連線";
            try {
                socket.connect(new InetSocketAddress(host, port), 2000);
                socket.setSoTimeout(3000);
                socket.setTcpNoDelay(true);
                step = "送出";
                socket.getOutputStream().write(all.toByteArray());
                socket.getOutputStream().flush();
                step = "等回答";
                InputStream in = socket.getInputStream();
                byte[] part = new byte[1024];
                for (int n; answer.size() < 1 << 16 && (n = in.read(part)) > 0; ) answer.write(part, 0, n);
            } catch (IOException e) {
                if (answer.size() == 0) throw new IOException(step + "時斷掉（" + e.getMessage() + "）", e);  // 有回答就看回答
            }
        }
        String said = new String(answer.toByteArray(), StandardCharsets.UTF_8);
        int end = said.indexOf("\r\n\r\n");
        String[] first = said.split("\r\n", 2)[0].split(" ");
        if (end < 0 || first.length < 2) throw new IOException("C4 沒有回答");
        if (first[1].equals("403") || first[1].equals("404")) throw new IOException("C4 還是舊版，要先更新並重開");
        if (!first[1].equals("200")) throw new IOException("C4 回答 " + first[1]);
        return said.substring(end + 4);
    }
}
