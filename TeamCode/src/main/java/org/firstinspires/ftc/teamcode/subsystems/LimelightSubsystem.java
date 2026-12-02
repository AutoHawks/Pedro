package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.SerialNumber;

import java.lang.reflect.Constructor;
import java.net.Inet4Address;
import java.net.InetAddress;
import java.net.InterfaceAddress;
import java.net.NetworkInterface;
import java.util.Enumeration;
import java.util.List;

public final class LimelightSubsystem {
    private static final long STATUS_REFRESH_MS = 1000;

    private final HardwareMap hardwareMap;
    private final String[] deviceNames;
    private final String directObjectName;
    private final String directIp;
    private final String subnetPrefix;
    private final int pollRateHz;
    private final boolean allowDirectConnection;

    private Limelight3A camera;
    private String source = "";
    private String error = "";
    private int pipeline;
    private LLStatus cachedStatus;
    private long cachedStatusMs;
    private boolean cachedStatusValid;
    private boolean ready;

    public LimelightSubsystem(
            HardwareMap hardwareMap,
            String[] deviceNames,
            String directObjectName,
            String directIp,
            String subnetPrefix,
            int pollRateHz,
            int initialPipeline,
            boolean allowDirectConnection
    ) {
        this.hardwareMap = hardwareMap;
        this.deviceNames = deviceNames.clone();
        this.directObjectName = directObjectName;
        this.directIp = directIp;
        this.subnetPrefix = subnetPrefix;
        this.pollRateHz = pollRateHz;
        this.pipeline = initialPipeline;
        this.allowDirectConnection = allowDirectConnection;
    }

    public void start() {
        findConfiguredCamera();
        if (camera == null && allowDirectConnection) {
            camera = connectDirect();
        }
        if (camera == null) {
            ready = false;
            if (error.isEmpty()) {
                error = allowDirectConnection
                        ? "No Limelight3A found (config or direct)"
                        : "No Limelight3A found in robot config";
            }
            return;
        }

        try {
            camera.setPollRateHz(pollRateHz);
            camera.pipelineSwitch(pipeline);
            camera.start();
            ready = true;
        } catch (RuntimeException e) {
            error = "Start failed: " + describe(e);
            ready = false;
        }
    }

    public boolean isReady() {
        return ready;
    }

    public String source() {
        return source;
    }

    public String error() {
        return error;
    }

    public int pipeline() {
        return pipeline;
    }

    public LLResult pollLatestResult() {
        if (!ready) {
            return null;
        }
        try {
            return camera.getLatestResult();
        } catch (RuntimeException e) {
            error = "Poll failed: " + describe(e);
            return null;
        }
    }

    public LLStatus cachedStatus() {
        if (camera == null || !ready) {
            return null;
        }
        long now = System.currentTimeMillis();
        if (!cachedStatusValid || now - cachedStatusMs > STATUS_REFRESH_MS) {
            try {
                cachedStatus = camera.getStatus();
                cachedStatusMs = now;
                cachedStatusValid = cachedStatus != null;
            } catch (RuntimeException e) {
                error = "Status failed: " + describe(e);
                cachedStatus = null;
                cachedStatusValid = false;
            }
        }
        return cachedStatus;
    }

    public void setPipeline(int pipeline) {
        this.pipeline = pipeline;
        if (camera != null && ready) {
            camera.pipelineSwitch(pipeline);
        }
    }

    public void reloadPipeline() {
        if (camera != null && ready) {
            camera.reloadPipeline();
        }
    }

    public void restartStream() {
        if (camera != null && ready) {
            camera.stop();
            camera.start();
        }
    }

    public void stop() {
        if (camera != null) {
            try {
                camera.stop();
            } catch (RuntimeException ignored) {
                // The camera is already unavailable during shutdown.
            }
        }
        ready = false;
    }

    private void findConfiguredCamera() {
        for (String name : deviceNames) {
            try {
                Limelight3A found = hardwareMap.tryGet(Limelight3A.class, name);
                if (found != null) {
                    camera = found;
                    source = "robot config \"" + name + "\"";
                    return;
                }
            } catch (RuntimeException ignored) {
                // Try the next configured device name.
            }
        }

        try {
            List<Limelight3A> cameras = hardwareMap.getAll(Limelight3A.class);
            if (cameras != null && !cameras.isEmpty()) {
                camera = cameras.get(0);
                source = "robot config (auto-found)";
            }
        } catch (RuntimeException ignored) {
            // Continue to direct connection if enabled.
        }
    }

    private Limelight3A connectDirect() {
        String localIp = null;
        String interfaceName = null;

        try {
            Enumeration<NetworkInterface> interfaces = NetworkInterface.getNetworkInterfaces();
            while (interfaces.hasMoreElements()) {
                NetworkInterface networkInterface = interfaces.nextElement();
                if (!networkInterface.isUp() || networkInterface.isLoopback()) {
                    continue;
                }
                for (InterfaceAddress interfaceAddress : networkInterface.getInterfaceAddresses()) {
                    InetAddress address = interfaceAddress.getAddress();
                    if (address instanceof Inet4Address) {
                        String ip = address.getHostAddress();
                        if (ip.startsWith(subnetPrefix) && !ip.equals(directIp)) {
                            localIp = ip;
                            interfaceName = networkInterface.getName();
                        }
                    }
                }
            }
        } catch (Exception e) {
            error = "Network scan failed: " + e.getMessage();
            return null;
        }

        if (localIp == null) {
            error = "Limelight not on " + subnetPrefix + "x.x; check the USB cable";
            return null;
        }

        try {
            Class<?> serialClass = Class.forName(
                    "org.firstinspires.ftc.robotcore.internal.usb.EthernetOverUsbSerialNumber");
            Object serial = serialClass
                    .getMethod("fromIpAddress", String.class, String.class)
                    .invoke(null, localIp, interfaceName);
            Constructor<Limelight3A> constructor = Limelight3A.class.getConstructor(
                    SerialNumber.class, String.class, InetAddress.class);
            Limelight3A directCamera = constructor.newInstance(
                    serial, directObjectName, InetAddress.getByName(directIp));

            source = "direct " + interfaceName + " " + localIp + " -> " + directIp;
            return directCamera;
        } catch (Throwable t) {
            error = "Direct connect failed: " + describe(t);
            return null;
        }
    }

    private static String describe(Throwable throwable) {
        String message = throwable.getMessage();
        return throwable.getClass().getSimpleName() + (message == null ? "" : ": " + message);
    }
}
