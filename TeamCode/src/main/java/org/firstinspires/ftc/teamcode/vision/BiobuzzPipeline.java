package org.firstinspires.ftc.teamcode.vision;

import org.opencv.core.Core;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.MatOfDouble;
import org.opencv.core.MatOfInt;
import org.opencv.core.MatOfPoint;
import org.opencv.core.MatOfPoint2f;
import org.opencv.core.Point;
import org.opencv.core.Rect;
import org.opencv.core.Scalar;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;
import org.openftc.easyopencv.OpenCvPipeline;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;

public class BiobuzzPipeline extends OpenCvPipeline {
    public enum Mode { ALL, POLLEN, NECTAR_RED, NECTAR_BLUE, NECTAR_ANY }

    public enum Stage { FINAL, MASK }

    public Mode mode = Mode.ALL;
    public Stage stage = Stage.FINAL;
    public boolean debugRejected = false;

    public Scalar yellowLo = new Scalar(20, 90, 100);
    public Scalar yellowHi = new Scalar(35, 255, 255);

    public Scalar redLo1 = new Scalar(0, 140, 110);
    public Scalar redHi1 = new Scalar(8, 255, 255);
    public Scalar redLo2 = new Scalar(172, 140, 110);
    public Scalar redHi2 = new Scalar(179, 255, 255);

    public Scalar blueLo = new Scalar(100, 160, 110);
    public Scalar blueHi = new Scalar(130, 255, 255);

    public double pollenMinMeanS = 90;
    public double pollenMinMeanV = 100;
    public double nectarMinMeanS = 130;
    public double nectarMinMeanV = 110;

    public double maxHueStd = 7;
    public double minSolidity = 0.85;
    public double pollenMinRadiusPx = 10;

    public double pollenDiameterCm = 7.1;
    public double nectarDiameterCm = 9.1;
    
    public double fx640 = 650; 
    public double fy640 = 650;

    public boolean useGroundPlane = true;
    public double camHeightCm = 25;
    public double camPitchDeg = 30;

    public boolean useConsistencyCheck = false;
    public double consistencyTol = 0.40;

    public double minRadiusPx = 8;
    public double maxRadiusFrac = 0.75;
    public double maxRangeCm = 250;
    public double minFillRatio = 0.60;
    public double minCircularity = 0.55;
    public double roiTopFraction = 0.0;

    public int blurKernel = 5;
    public int closeKernel = 9;
    public int openKernel = 3;

    public int confirmFrames = 5;
    public int maxMissFrames = 4;
    public double matchDistPx = 60;
    public double smoothing = 0.5;

    public static class Detection {
        public String type;
        public double u, v;
        public double radiusPx;
        public double x, y, z;
        public double zBySize;
        public double groundRight;
        public double groundForward;
        public double rangeCm;
        public double bearingDeg;
        public double score;
        public double consistency;
        public double dxPx, dyPx;
        public double nx, ny;

        public Detection copy() {
            Detection c = new Detection();
            c.type = type; c.u = u; c.v = v; c.radiusPx = radiusPx;
            c.x = x; c.y = y; c.z = z; c.zBySize = zBySize;
            c.groundRight = groundRight; c.groundForward = groundForward;
            c.rangeCm = rangeCm; c.bearingDeg = bearingDeg;
            c.score = score; c.consistency = consistency;
            c.dxPx = dxPx; c.dyPx = dyPx; c.nx = nx; c.ny = ny;
            return c;
        }
    }

    private static class Track {
        Detection d;
        int hits = 1;
        int misses = 0;
    }

    private volatile List<Detection> latest = new ArrayList<>();
    private final List<Track> tracks = new ArrayList<>();

    public List<Detection> getDetections() {
        return new ArrayList<>(latest);
    }

    public double[] getZY(String type) {
        Detection d = getNearest(type);
        return d == null ? null : new double[]{d.z, d.y};
    }

    public double[] getOffsetPx(String type) {
        Detection d = getNearest(type);
        return d == null ? null : new double[]{d.dxPx, d.dyPx};
    }

    public double[] getOffsetNorm(String type) {
        Detection d = getNearest(type);
        return d == null ? null : new double[]{d.nx, d.ny};
    }

    public Detection getNearest(String type) {
        for (Detection d : latest) {
            if (type == null || d.type.equals(type)) return d;
        }
        return null;
    }

    private final Mat rgb = new Mat();
    private final Mat blurred = new Mat();
    private final Mat hsv = new Mat();
    private final Mat tmpMask = new Mat();
    private final Mat maskYellow = new Mat();
    private final Mat maskRed = new Mat();
    private final Mat maskBlue = new Mat();
    private final Mat maskView = new Mat();
    private final Mat hierarchy = new Mat();

    private double fx, fy, cx, cy;

    @Override
    public Mat processFrame(Mat input) {
        if (input.channels() == 4) Imgproc.cvtColor(input, rgb, Imgproc.COLOR_RGBA2RGB);
        else input.copyTo(rgb);

        int k = Math.max(1, blurKernel | 1);
        Imgproc.GaussianBlur(rgb, blurred, new Size(k, k), 0);
        Imgproc.cvtColor(blurred, hsv, Imgproc.COLOR_RGB2HSV);

        double s = input.cols() / 640.0;
        fx = fx640 * s;
        fy = fy640 * s;
        cx = input.cols() / 2.0;
        cy = input.rows() / 2.0;

        boolean wantPollen = mode == Mode.ALL || mode == Mode.POLLEN;
        boolean wantRed = mode == Mode.ALL || mode == Mode.NECTAR_RED || mode == Mode.NECTAR_ANY;
        boolean wantBlue = mode == Mode.ALL || mode == Mode.NECTAR_BLUE || mode == Mode.NECTAR_ANY;

        List<Detection> candidates = new ArrayList<>();

        if (wantPollen) {
            Core.inRange(hsv, yellowLo, yellowHi, maskYellow);
            cleanup(maskYellow);
            detect("POLLEN", maskYellow, pollenDiameterCm, input, candidates);
        } else {
            maskYellow.release();
        }

        if (wantRed) {
            Core.inRange(hsv, redLo1, redHi1, maskRed);
            Core.inRange(hsv, redLo2, redHi2, tmpMask);
            Core.bitwise_or(maskRed, tmpMask, maskRed);
            cleanup(maskRed);
            detect("NECTAR_RED", maskRed, nectarDiameterCm, input, candidates);
        } else {
            maskRed.release();
        }

        if (wantBlue) {
            Core.inRange(hsv, blueLo, blueHi, maskBlue);
            cleanup(maskBlue);
            detect("NECTAR_BLUE", maskBlue, nectarDiameterCm, input, candidates);
        } else {
            maskBlue.release();
        }

        List<Detection> confirmed = updateTracks(candidates);
        Collections.sort(confirmed, new Comparator<Detection>() {
            @Override
            public int compare(Detection a, Detection b) {
                return Double.compare(a.rangeCm, b.rangeCm);
            }
        });
        latest = confirmed;

        Scalar white = new Scalar(255, 255, 255, 255);
        Imgproc.line(input, new Point(cx - 15, cy), new Point(cx + 15, cy), white, 1);
        Imgproc.line(input, new Point(cx, cy - 15), new Point(cx, cy + 15), white, 1);

        for (Detection d : confirmed) {
            Scalar col = colorFor(d.type);
            Imgproc.line(input, new Point(cx, cy), new Point(d.u, d.v), col, 1);
            Point c = new Point(d.u, d.v);
            Imgproc.circle(input, c, (int) Math.round(d.radiusPx), col, 2);
            Imgproc.circle(input, c, 2, col, -1);
            Imgproc.putText(input,
                    String.format("%s %s%.0f %s%.0f", d.type.replace("NECTAR_", "N-"),
                            d.dxPx >= 0 ? "R" : "L", Math.abs(d.dxPx),
                            d.dyPx >= 0 ? "U" : "D", Math.abs(d.dyPx)),
                    new Point(Math.max(2, d.u - d.radiusPx), Math.max(16, d.v - d.radiusPx - 8)),
                    Imgproc.FONT_HERSHEY_SIMPLEX, 0.7, col, 2);
        }

        if (stage == Stage.MASK) {
            Mat combined = Mat.zeros(input.rows(), input.cols(), CvType.CV_8UC1);
            if (wantPollen) Core.bitwise_or(combined, maskYellow, combined);
            if (wantRed) Core.bitwise_or(combined, maskRed, combined);
            if (wantBlue) Core.bitwise_or(combined, maskBlue, combined);
            Imgproc.cvtColor(combined, maskView, Imgproc.COLOR_GRAY2RGBA);
            combined.release();
            maskView.copyTo(input);
        }
        return input;
    }

    private void cleanup(Mat mask) {
        int top = (int) Math.round(mask.rows() * Math.max(0, Math.min(1, roiTopFraction)));
        if (top > 0) {
            Imgproc.rectangle(mask, new Point(0, 0), new Point(mask.cols(), top), new Scalar(0), -1);
        }
        int c = Math.max(1, closeKernel | 1);
        int o = Math.max(1, openKernel | 1);
        Mat kc = Imgproc.getStructuringElement(Imgproc.MORPH_ELLIPSE, new Size(c, c));
        Mat ko = Imgproc.getStructuringElement(Imgproc.MORPH_ELLIPSE, new Size(o, o));
        Imgproc.morphologyEx(mask, mask, Imgproc.MORPH_CLOSE, kc);
        Imgproc.morphologyEx(mask, mask, Imgproc.MORPH_OPEN, ko);
        kc.release();
        ko.release();
    }

    private void detect(String type, Mat mask, double diameterCm, Mat canvas, List<Detection> out) {
        List<MatOfPoint> contours = new ArrayList<>();
        Imgproc.findContours(mask, contours, hierarchy, Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_SIMPLE);

        for (MatOfPoint cnt : contours) {
            double area = Imgproc.contourArea(cnt);
            if (area < Math.PI * minRadiusPx * minRadiusPx * 0.5) { cnt.release(); continue; }

            Point[] pts = cnt.toArray();
            MatOfInt hullIdx = new MatOfInt();
            Imgproc.convexHull(cnt, hullIdx);
            int[] idx = hullIdx.toArray();
            hullIdx.release();
            Point[] hp = new Point[idx.length];
            for (int i = 0; i < idx.length; i++) hp[i] = pts[idx[i]];
            MatOfPoint2f hull2f = new MatOfPoint2f(hp);
            double hullArea = Imgproc.contourArea(hull2f);
            double perimeter = Imgproc.arcLength(hull2f, true);
            Point center = new Point();
            float[] radius = new float[1];
            Imgproc.minEnclosingCircle(hull2f, center, radius);
            hull2f.release();

            Rect br = Imgproc.boundingRect(cnt);
            boolean clipped = br.x <= 1 || br.y <= 1
                    || br.x + br.width >= mask.cols() - 1
                    || br.y + br.height >= mask.rows() - 1;
            cnt.release();

            double circleArea = Math.PI * radius[0] * radius[0];
            double fill = hullArea / circleArea;
            double circularity = perimeter > 0 ? 4 * Math.PI * hullArea / (perimeter * perimeter) : 0;
            double solidity = hullArea > 0 ? area / hullArea : 0;
            double minR = type.equals("POLLEN") ? Math.max(minRadiusPx, pollenMinRadiusPx) : minRadiusPx;
            double maxRadiusPx = maxRadiusFrac * Math.min(mask.cols(), mask.rows());

            String reject = null;
            if (clipped) {
                if (fill < 0.35) reject = "F";
            } else if (radius[0] < minR || radius[0] > maxRadiusPx) reject = "R";
            else if (fill < minFillRatio) reject = "F";
            else if (circularity < minCircularity) reject = "C";
            else if (solidity < minSolidity) reject = "L";

            double meanS = 0, meanV = 0, hueStd = 0;
            if (reject == null) {
                int r = (int) Math.ceil(radius[0]);
                int x0 = Math.max(0, (int) center.x - r);
                int y0 = Math.max(0, (int) center.y - r);
                int x1 = Math.min(mask.cols(), (int) center.x + r + 1);
                int y1 = Math.min(mask.rows(), (int) center.y + r + 1);
                if (x1 - x0 > 1 && y1 - y0 > 1) {
                    Rect roi = new Rect(x0, y0, x1 - x0, y1 - y0);
                    Mat subMask = mask.submat(roi);
                    Mat subHsv = hsv.submat(roi);
                    MatOfDouble mu = new MatOfDouble();
                    MatOfDouble sd = new MatOfDouble();
                    Core.meanStdDev(subHsv, mu, sd, subMask);
                    double[] muA = mu.toArray();
                    double[] sdA = sd.toArray();
                    mu.release();
                    sd.release();
                    meanS = muA[1];
                    meanV = muA[2];
                    hueStd = sdA[0];
                    subMask.release();
                    subHsv.release();
                }
                boolean isPollen = type.equals("POLLEN");
                double needS = isPollen ? pollenMinMeanS : nectarMinMeanS;
                double needV = isPollen ? pollenMinMeanV : nectarMinMeanV;
                if (meanS < needS) reject = "S";
                else if (meanV < needV) reject = "V";
                else if (!clipped && !type.equals("NECTAR_RED") && hueStd > maxHueStd) reject = "H";
            }

            Detection d = new Detection();
            d.type = type;
            d.u = center.x;
            d.v = center.y;
            d.radiusPx = radius[0];
            d.score = Math.min(1.0, 0.5 * Math.min(1.0, fill) + 0.5 * Math.min(1.0, circularity));
            locate(d, diameterCm);

            if (reject == null && d.rangeCm > maxRangeCm) reject = "D";
            if (reject == null && useConsistencyCheck && !clipped && Math.abs(d.consistency - 1.0) > consistencyTol) {
                reject = "K";
            }

            if (reject != null) {
                if (debugRejected) {
                    Scalar gray = new Scalar(160, 160, 160, 255);
                    Imgproc.circle(canvas, center, (int) Math.max(3, Math.round(radius[0])), gray, 1);
                    Imgproc.putText(canvas, reject, new Point(center.x - 4, center.y + 4),
                            Imgproc.FONT_HERSHEY_SIMPLEX, 0.6, gray, 2);
                }
                continue;
            }
            out.add(d);
        }
    }

    private List<Detection> updateTracks(List<Detection> dets) {
        boolean[] used = new boolean[dets.size()];

        for (Track t : tracks) {
            int best = -1;
            double bestDist = matchDistPx;
            for (int i = 0; i < dets.size(); i++) {
                if (used[i]) continue;
                Detection c = dets.get(i);
                if (!c.type.equals(t.d.type)) continue;
                double dist = Math.hypot(c.u - t.d.u, c.v - t.d.v);
                if (dist < bestDist) { bestDist = dist; best = i; }
            }
            if (best >= 0) {
                used[best] = true;
                Detection c = dets.get(best);
                double a = Math.max(0.05, Math.min(1.0, smoothing));
                t.d.u += a * (c.u - t.d.u);
                t.d.v += a * (c.v - t.d.v);
                t.d.radiusPx += a * (c.radiusPx - t.d.radiusPx);
                t.d.score = c.score;
                locate(t.d, diameterFor(t.d.type));
                t.hits++;
                t.misses = 0;
            } else {
                t.misses++;
            }
        }

        for (int i = tracks.size() - 1; i >= 0; i--) {
            if (tracks.get(i).misses > maxMissFrames) tracks.remove(i);
        }
        for (int i = 0; i < dets.size(); i++) {
            if (!used[i]) {
                Track t = new Track();
                t.d = dets.get(i);
                tracks.add(t);
            }
        }

        List<Detection> confirmed = new ArrayList<>();
        for (Track t : tracks) {
            if (t.hits >= confirmFrames && t.misses == 0) confirmed.add(t.d.copy());
        }
        return confirmed;
    }

    private void locate(Detection d, double diameterCm) {
        double rBall = diameterCm / 2.0;
        double dx = (d.u - cx) / fx;
        double dy = (d.v - cy) / fy;

        d.dxPx = d.u - cx;
        d.dyPx = cy - d.v;
        d.nx = d.dxPx / cx;
        d.ny = d.dyPx / cy;

        double f = 0.5 * (fx + fy);
        d.zBySize = f * diameterCm / (2.0 * d.radiusPx);

        double z = d.zBySize;
        double th = Math.toRadians(camPitchDeg);
        d.consistency = 1.0;

        if (useGroundPlane) {
            double rayDown = dy * Math.cos(th) + Math.sin(th);
            if (rayDown > 1e-3 && camHeightCm > rBall) {
                z = (camHeightCm - rBall) / rayDown;
                d.consistency = d.zBySize / z;
            }
        }

        d.z = z;
        d.x = z * dx;
        d.y = z * dy;
        d.groundRight = d.x;
        d.groundForward = d.z * (-dy * Math.sin(th) + Math.cos(th));
        d.rangeCm = Math.hypot(d.groundRight, d.groundForward);
        d.bearingDeg = Math.toDegrees(Math.atan2(d.groundRight, d.groundForward));
    }

    private double diameterFor(String type) {
        return type.equals("POLLEN") ? pollenDiameterCm : nectarDiameterCm;
    }

    private Scalar colorFor(String type) {
        if (type.equals("POLLEN")) return new Scalar(255, 255, 0, 255);
        if (type.equals("NECTAR_RED")) return new Scalar(255, 60, 60, 255);
        return new Scalar(60, 120, 255, 255);
    }

    public static class PollenPipeline extends BiobuzzPipeline {
        public PollenPipeline() { mode = Mode.POLLEN; }
    }

    public static class NectarPipeline extends BiobuzzPipeline {
        public NectarPipeline() { mode = Mode.NECTAR_ANY; }
    }

    public static class AllianceNectarRedPipeline extends BiobuzzPipeline {
        public AllianceNectarRedPipeline() { mode = Mode.NECTAR_RED; }
    }

    public static class AllianceNectarBluePipeline extends BiobuzzPipeline {
        public AllianceNectarBluePipeline() { mode = Mode.NECTAR_BLUE; }
    }
}
