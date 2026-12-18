package autonomy.app;

import autonomy.io.ReplayRobotIO;
import autonomy.io.RobotIO;
import autonomy.io.RosRobotIO;
import autonomy.sim.SimRobotIO;
import autonomy.sim.SimWorld;
import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.node.ArrayNode;
import com.fasterxml.jackson.databind.node.ObjectNode;
import com.javiergs.turtle4j.TurtleClient;
import java.nio.file.Path;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.atomic.AtomicBoolean;
import javax.swing.SwingUtilities;

/**
 * Fake TurtleBot 4 on a rosbridge server, so REAL mode can be tested end to end without the robot, for
 * example against the Turtlesim Docker simulator's rosbridge. The data comes from one of two sources:
 * <ul>
 * <li>Simulator (default): runs {@link SimRobotIO}, drives it from {@code geometry_msgs/msg/Twist}
 * messages on {@code /cmd_vel_unstamped}, and shows the ground truth in a view-only {@link SimViewer}
 * window.</li>
 * <li>Recording ({@code --replay <session>}): plays a session from the real robot with
 * {@link ReplayRobotIO}, like {@code ros2 bag play}. Velocity commands are ignored. Stop with Ctrl+C.</li>
 * </ul>
 * Either way, lidar is published on {@code /scan} and odometry on {@code /odom}. Start the bridge first,
 * then run any app with {@code --real ws://localhost:9090}, because apps discover topics when they connect.
 * <p>
 * Usage: {@code [endpoint] [--replay <session> [--speed x] [--loop]] [--lidar-offset <deg>]}. The
 * endpoint defaults to {@code ws://localhost:9090}. {@code --lidar-offset 90} rotates simulated scans the
 * way the real TurtleBot 4's lidar is mounted. Recordings are already in the robot's lidar frame, so
 * apps reading a replay need {@code --lidar-offset 90} while the bridge needs none.
 */
public final class SimBridge {
    /** Topic the bridge publishes lidar scans on. */
    public static final String SCAN_TOPIC = "/scan";
    /** Topic the bridge publishes odometry on. */
    public static final String ODOM_TOPIC = "/odom";
    /** Topic the bridge takes velocity commands from. */
    public static final String CMD_TOPIC = "/cmd_vel_unstamped";

    private SimBridge() { }

    /**
     * Connects to rosbridge, starts the simulator or the replay, and blocks until the simulator window is
     * closed or the program is interrupted.
     *
     * @param args command-line options described in the class documentation
     * @throws Exception if the connection fails
     */
    public static void main(String[] args) throws Exception {
        String endpoint = "ws://localhost:9090";
        double lidarOffset = 0.0;
        String replay = null;
        double speed = 1.0;
        boolean loop = false;
        for (int i = 0; i < args.length; i++) {
            if (args[i].equals("--lidar-offset")) {
                lidarOffset = Math.toRadians(Double.parseDouble(value(args, ++i)));
            } else if (args[i].equals("--replay")) {
                replay = value(args, ++i);
            } else if (args[i].equals("--speed")) {
                speed = Double.parseDouble(value(args, ++i));
            } else if (args[i].equals("--loop")) {
                loop = true;
            } else if (args[i].startsWith("--")) {
                throw new IllegalArgumentException("Unknown option: " + args[i]);
            } else {
                endpoint = args[i];
            }
        }
        double offset = lidarOffset;

        SimRobotIO sim = replay == null ? new SimRobotIO(SimWorld.defaultRoom()) : null;
        RobotIO source = sim != null ? sim : new ReplayRobotIO(Path.of(replay), speed, loop);
        TurtleClient client = new TurtleClient(endpoint);
        client.connect();
        AtomicBoolean warned = new AtomicBoolean();

        if (sim != null) {
            client.subscribe(CMD_TOPIC, RosRobotIO.TWIST, msg -> sim.setVelocity(
                    msg.path("linear").path("x").asDouble(), msg.path("angular").path("z").asDouble()));
        }
        source.addScanListener(scan -> publish(client, SCAN_TOPIC, RosRobotIO.LASER_SCAN, toRosScan(scan, offset), warned));
        source.addPoseListener(pose -> publish(client, ODOM_TOPIC, RosRobotIO.ODOMETRY, pose.toOdometryJson(), warned));

        CountDownLatch closed = new CountDownLatch(1);
        Runnable shutdown = () -> {
            source.close();
            client.close();
            closed.countDown();
        };
        if (sim != null) {
            SwingUtilities.invokeAndWait(() -> SimViewer.open(sim, null, shutdown));
            sim.start();
        } else {
            Runtime.getRuntime().addShutdownHook(new Thread(shutdown));
            ((ReplayRobotIO) source).start();
        }
        System.out.println("SimBridge on " + endpoint + ": " + source.describe() + ", publishing " + SCAN_TOPIC
                + " and " + ODOM_TOPIC + (sim != null ? ", listening on " + CMD_TOPIC : "")
                + ". Now run an app with --real " + endpoint
                + (sim == null ? " --lidar-offset 90" : offset != 0.0 ? " --lidar-offset " + Math.round(Math.toDegrees(offset)) : ""));
        closed.await();
    }

    /**
     * Returns the value following a flag, or fails if it is missing.
     *
     * @param args command-line arguments
     * @param index position of the value
     * @return the value
     */
    private static String value(String[] args, int index) {
        if (index >= args.length) throw new IllegalArgumentException(args[index - 1] + " needs a value");
        return args[index];
    }

    /**
     * Converts a scan to a {@code sensor_msgs/msg/LaserScan} message that rosbridge accepts.
     * Invalid beams are sent as {@code 0.0}, which is below {@code range_min} and therefore invalid to the
     * receiver, because JSON cannot carry infinity or NaN. The angles are shifted by the lidar offset.
     *
     * @param scan scan to publish
     * @param lidarOffsetRad rotation from lidar angle 0 to robot forward, in radians
     * @return the message
     */
    static ObjectNode toRosScan(RobotIO.Scan scan, double lidarOffsetRad) {
        ObjectNode msg = scan.toJson();
        msg.put("angle_min", scan.angleMin() - lidarOffsetRad);
        msg.put("angle_max", scan.angle(Math.max(0, scan.ranges().length - 1)) - lidarOffsetRad);
        ArrayNode ranges = msg.putArray("ranges");
        for (int i = 0; i < scan.ranges().length; i++) {
            ranges.add(scan.isValid(i) ? scan.ranges()[i] : 0.0);
        }
        return msg;
    }

    /**
     * Publishes one message, printing the first failure instead of stopping the simulator.
     *
     * @param client rosbridge client
     * @param topic topic to publish on
     * @param type ROS message type
     * @param msg message body
     * @param warned set after the first failure is printed
     */
    private static void publish(TurtleClient client, String topic, String type, JsonNode msg, AtomicBoolean warned) {
        try {
            client.publish(topic, type, msg);
        } catch (RuntimeException ex) {
            if (warned.compareAndSet(false, true)) System.err.println("Publish failed: " + ex.getMessage());
        }
    }
}
