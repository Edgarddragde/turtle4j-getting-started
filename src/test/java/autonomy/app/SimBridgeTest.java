package autonomy.app;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import autonomy.io.RobotIO;
import autonomy.safety.CollisionDetector;
import autonomy.sim.SimRobotIO;
import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import java.io.BufferedReader;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import java.util.Arrays;
import java.util.zip.GZIPInputStream;
import org.junit.jupiter.api.Test;

/**
 * Tests that {@link SimBridge} produces scans that arrive at {@code RosRobotIO} with the same meaning
 * they had in the simulator or the recording.
 */
class SimBridgeTest {

    /**
     * Builds a simulator-style scan with one obstacle straight ahead and every other beam a dropout.
     *
     * @return the scan
     */
    private static RobotIO.Scan obstacleAhead() {
        double[] ranges = new double[SimRobotIO.BEAMS];
        Arrays.fill(ranges, Double.POSITIVE_INFINITY);
        for (int i = 0; i < ranges.length; i++) {
            double a = SimRobotIO.ANGLE_MIN + i * SimRobotIO.ANGLE_INCREMENT;
            if (Math.abs(a) < Math.toRadians(2)) ranges[i] = SimRobotIO.ROBOT_RADIUS + 0.10;
        }
        return new RobotIO.Scan(1_000L, SimRobotIO.FRAME_ID, SimRobotIO.ANGLE_MIN, SimRobotIO.ANGLE_INCREMENT,
                SimRobotIO.RANGE_MIN, SimRobotIO.RANGE_MAX, ranges);
    }

    /**
     * Dropouts are sent as finite zeros and are read back as invalid beams.
     */
    @Test
    void dropoutsBecomeInvalidZeros() {
        JsonNode msg = SimBridge.toRosScan(obstacleAhead(), 0.0);
        for (JsonNode range : msg.path("ranges")) assertTrue(range.isNumber());
        RobotIO.Scan back = RobotIO.Scan.fromJson(msg);
        assertFalse(back.isValid(0));
        assertTrue(back.isValid(back.nearestIndex()));
        assertEquals(SimRobotIO.ROBOT_RADIUS + 0.10, back.ranges()[back.nearestIndex()], 1e-12);
    }

    /**
     * With a 90 degree offset, an obstacle ahead in the simulator is FRONT STOP for an app run with
     * {@code --lidar-offset 90}, and on the robot's right for an app run without it.
     */
    @Test
    void lidarOffsetMatchesTheApps() {
        RobotIO.Scan back = RobotIO.Scan.fromJson(SimBridge.toRosScan(obstacleAhead(), Math.toRadians(90)));
        CollisionDetector withOffset = new CollisionDetector(CollisionDetector.Config.defaults().withLidarOffsetDegrees(90));
        assertEquals(CollisionDetector.Level.STOP, withOffset.update(back).level(CollisionDetector.Zone.FRONT));
        CollisionDetector withoutOffset = new CollisionDetector(CollisionDetector.Config.defaults());
        assertEquals(CollisionDetector.Level.STOP, withoutOffset.update(back).level(CollisionDetector.Zone.RIGHT));
    }

    /**
     * A real recorded scan keeps every valid beam, unchanged, after passing through the bridge.
     *
     * @throws Exception if the test recording cannot be read
     */
    @Test
    void realScanSurvivesTheBridge() throws Exception {
        ObjectMapper json = new ObjectMapper();
        RobotIO.Scan recorded = null;
        try (BufferedReader reader = new BufferedReader(new InputStreamReader(new GZIPInputStream(
                SimBridgeTest.class.getResourceAsStream("/sessions/2026-12-17_093131.jsonl.gz")), StandardCharsets.UTF_8))) {
            String line;
            while (recorded == null && (line = reader.readLine()) != null) {
                JsonNode record = json.readTree(line);
                if ("/scan".equals(record.path("topic").asText())) recorded = RobotIO.Scan.fromJson(record.path("msg"));
            }
        }
        RobotIO.Scan back = RobotIO.Scan.fromJson(SimBridge.toRosScan(recorded, 0.0));
        assertEquals(recorded.angleMin(), back.angleMin(), 1e-12);
        int valid = 0;
        for (int i = 0; i < recorded.ranges().length; i++) {
            assertEquals(recorded.isValid(i), back.isValid(i));
            if (recorded.isValid(i)) {
                assertEquals(recorded.ranges()[i], back.ranges()[i], 1e-12);
                valid++;
            }
        }
        assertTrue(valid > 400, "valid beams " + valid);
    }
}
