package org.firstinspires.ftc.teamcode.subsystems;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStreamReader;
import java.io.OutputStream;
import java.net.InetSocketAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.nio.charset.StandardCharsets;

public class KeyboardServer {
    public static final int W = 1;
    public static final int A = 2;
    public static final int S = 4;
    public static final int D = 8;
    public static final int SPIN_LEFT = 16;
    public static final int SPIN_RIGHT = 32;
    public static final int DRIFT_LEFT = 64;
    public static final int DRIFT_RIGHT = 128;
    public static final int SLOW = 256;
    public static final int RESET = 512;

    private static final long TIMEOUT_MS = 300;

    private static volatile int keys = 0;
    private static volatile long lastUpdate = 0;
    private static volatile boolean started = false;
    private static volatile String error = "";
    private static volatile int port = 0;

    public static synchronized void start(int listenPort) {
        if (started) return;
        started = true;
        port = listenPort;
        error = "";
        Thread thread = new Thread(() -> run(listenPort), "KeyboardServer");
        thread.setDaemon(true);
        thread.start();
    }

    public static boolean isActive() {
        return System.currentTimeMillis() - lastUpdate < TIMEOUT_MS;
    }

    public static int keys() {
        return isActive() ? keys : 0;
    }

    public static boolean has(int key) {
        return (keys() & key) != 0;
    }

    public static String status() {
        if (!error.isEmpty()) return "error: " + error;
        if (!started) return "off";
        if (isActive()) return "connected";
        return "open http://192.168.43.1:" + port + " in a browser";
    }

    private static void run(int listenPort) {
        try (ServerSocket server = new ServerSocket()) {
            server.setReuseAddress(true);
            server.bind(new InetSocketAddress(listenPort));
            while (!Thread.currentThread().isInterrupted()) {
                try (Socket socket = server.accept()) {
                    socket.setSoTimeout(1000);
                    socket.setTcpNoDelay(true);
                    handle(socket);
                } catch (IOException ignored) {
                }
            }
        } catch (IOException e) {
            error = String.valueOf(e.getMessage());
            started = false;
        }
    }

    private static void handle(Socket socket) throws IOException {
        BufferedReader in = new BufferedReader(new InputStreamReader(socket.getInputStream(), StandardCharsets.US_ASCII));
        String requestLine = in.readLine();
        if (requestLine == null) return;
        String line;
        while ((line = in.readLine()) != null && !line.isEmpty()) {
        }

        String[] parts = requestLine.split(" ");
        String path = parts.length > 1 ? parts[1] : "/";

        if (path.startsWith("/k")) {
            keys = parseKeys(path);
            lastUpdate = System.currentTimeMillis();
            respond(socket, "text/plain", "ok");
        } else if (path.equals("/") || path.startsWith("/?")) {
            respond(socket, "text/html; charset=utf-8", PAGE);
        } else {
            respond(socket, "text/plain", "");
        }
    }

    private static int parseKeys(String path) {
        int index = path.indexOf("b=");
        if (index < 0) return 0;
        int end = path.indexOf('&', index);
        String value = end < 0 ? path.substring(index + 2) : path.substring(index + 2, end);
        try {
            return Integer.parseInt(value);
        } catch (NumberFormatException e) {
            return 0;
        }
    }

    private static void respond(Socket socket, String type, String body) throws IOException {
        byte[] bytes = body.getBytes(StandardCharsets.UTF_8);
        String header = "HTTP/1.1 200 OK\r\n"
                + "Content-Type: " + type + "\r\n"
                + "Content-Length: " + bytes.length + "\r\n"
                + "Cache-Control: no-store\r\n"
                + "Access-Control-Allow-Origin: *\r\n"
                + "Connection: close\r\n\r\n";
        OutputStream out = socket.getOutputStream();
        out.write(header.getBytes(StandardCharsets.US_ASCII));
        out.write(bytes);
        out.flush();
    }

    private static final String PAGE = "<!doctype html><html><head><meta charset=utf-8>"
            + "<meta name=viewport content='width=device-width,initial-scale=1'><title>Keyboard Drive</title>"
            + "<style>"
            + "body{font-family:system-ui,sans-serif;background:#0f1115;color:#e8e8e8;text-align:center;margin:0;padding:24px;user-select:none}"
            + "h1{font-size:22px;margin:0 0 8px}"
            + "#st{display:inline-block;padding:6px 14px;border-radius:20px;background:#5a1d1d;margin-bottom:18px}"
            + "#st.ok{background:#1d5a33}"
            + ".row{margin:6px 0}"
            + ".k{display:inline-block;min-width:58px;height:58px;line-height:58px;margin:3px;padding:0 6px;border:2px solid #3a3f4b;border-radius:10px;font-weight:700;background:#181b22;transition:background .05s}"
            + ".k.on{background:#f2c21b;color:#111;border-color:#f2c21b}"
            + ".k small{display:block;font-size:10px;line-height:10px;margin-top:-14px;font-weight:400;opacity:.7}"
            + "p{opacity:.75;font-size:14px}"
            + "</style></head><body>"
            + "<h1>Keyboard Drive</h1><div id=st>not connected</div>"
            + "<div class=row><span class=k data-b=64>Q<small>drift</small></span><span class=k data-b=1>W</span><span class=k data-b=128>E<small>drift</small></span><span class=k data-b=512>R<small>reset</small></span></div>"
            + "<div class=row><span class=k data-b=2>A</span><span class=k data-b=4>S</span><span class=k data-b=8>D</span></div>"
            + "<div class=row><span class=k data-b=16>&larr;<small>spin</small></span><span class=k data-b=32>&rarr;<small>spin</small></span><span class=k data-b=256>Shift<small>slow</small></span></div>"
            + "<p>WASD move &middot; &larr; &rarr; spin &middot; Q / E drift &middot; Shift slow &middot; R reset &quot;away from me&quot;</p>"
            + "<p>Keep this tab focused. Releasing everything or leaving the tab stops the robot.</p>"
            + "<script>"
            + "var map={KeyW:1,KeyA:2,KeyS:4,KeyD:8,ArrowLeft:16,ArrowRight:32,KeyQ:64,KeyE:128,ShiftLeft:256,ShiftRight:256,KeyR:512,KeyJ:16,KeyL:32};"
            + "var down={};var busy=false;var fails=0;"
            + "function bits(){var b=0;for(var c in down){if(down[c])b|=map[c];}return b;}"
            + "function paint(){var b=bits();document.querySelectorAll('.k').forEach(function(e){e.classList.toggle('on',(b&+e.dataset.b)!=0);});}"
            + "addEventListener('keydown',function(e){if(map[e.code]){down[e.code]=true;e.preventDefault();paint();}});"
            + "addEventListener('keyup',function(e){if(map[e.code]){down[e.code]=false;e.preventDefault();paint();}});"
            + "addEventListener('blur',function(){down={};paint();});"
            + "document.addEventListener('visibilitychange',function(){if(document.hidden){down={};paint();}});"
            + "var st=document.getElementById('st');"
            + "setInterval(function(){if(busy)return;busy=true;"
            + "fetch('/k?b='+bits()+'&t='+Date.now(),{cache:'no-store'}).then(function(){fails=0;st.textContent='connected';st.className='ok';})"
            + ".catch(function(){fails++;if(fails>3){st.textContent='not connected';st.className='';}})"
            + ".finally(function(){busy=false;});},50);"
            + "</script></body></html>";
}
