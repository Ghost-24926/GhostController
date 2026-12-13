//
//package org.firstinspires.ftc.teamcode.vision;
//
//import android.content.Context;
//import android.graphics.Canvas;
//import android.graphics.Color;
//import android.graphics.Paint;
//
//import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
//import org.firstinspires.ftc.vision.VisionProcessor;
//
//import org.opencv.core.Core;
//import org.opencv.core.CvType;
//import org.opencv.core.Mat;
//import org.opencv.core.Scalar;
//import org.opencv.core.Size;
//import org.opencv.imgproc.Imgproc;
//
//import org.tensorflow.lite.DataType;
//import org.tensorflow.lite.Interpreter;
//import org.tensorflow.lite.Tensor;
//
//import java.io.InputStream;
//import java.io.ByteArrayOutputStream;
//import java.io.IOException;
//
//import java.nio.ByteBuffer;
//import java.nio.ByteOrder;
//
//import java.util.ArrayList;
//import java.util.Collections;
//import java.util.List;
//
//public class Processor implements VisionProcessor, AutoCloseable {
//
//    private static final int MODEL_SIZE = 160;
//
//    private static final float CONFIDENCE_THRESHOLD = 0.5f;
//
//    // true, если модель возвращает координаты от 0 до 1.
//    private static final boolean NORMALIZED_COORDINATES = true;
//
//    private final Context context;
//
//    private Interpreter model;
//
//    private ByteBuffer inputBuffer;
//    private ByteBuffer outputBuffer;
//
//    private Tensor inputTensor;
//    private Tensor outputTensor;
//
//    private boolean nchw;
//
//    private final Mat resized = new Mat();
//    private final Mat letterboxed = new Mat();
//    private final Mat converted = new Mat();
//    private final Mat rgb = new Mat();
//
//    private Mat inputMat;
//
//    private byte[] bytePixels;
//    private float[] floatPixels;
//
//    private double resizeScale;
//    private int padX;
//    private int padY;
//
//    private final Paint boxPaint = new Paint();
//    private final Paint textPaint = new Paint();
//
//    private volatile long inferenceTimeNanos;
//
//    private volatile List<Detection> detections =
//            Collections.emptyList();
//
//    public Processor(Context context) {
//        this.context = context.getApplicationContext();
//    }
//
//    @Override
//    public void init(
//            int width,
//            int height,
//            CameraCalibration calibration
//    ) {
//        Interpreter.Options options =
//                new Interpreter.Options();
//
//        options.setNumThreads(2);
//        options.setUseXNNPACK(true);
//
//        try {
//            model = new Interpreter(
//                    loadModel("models/best_int8.tflite"),
//                    options
//            );
//        } catch (IOException e) {
//            throw new IllegalStateException(
//                    "Failed to load YOLO model", e
//            );
//        }
//
//        model.allocateTensors();
//
//        inputTensor = model.getInputTensor(0);
//        outputTensor = model.getOutputTensor(0);
//
//        inputBuffer = ByteBuffer
//                .allocateDirect(inputTensor.numBytes())
//                .order(ByteOrder.nativeOrder());
//
//        outputBuffer = ByteBuffer
//                .allocateDirect(outputTensor.numBytes())
//                .order(ByteOrder.nativeOrder());
//
//        int[] shape = inputTensor.shape();
//
//        if (shape.length != 4 || shape[0] != 1) {
//            throw new IllegalStateException(
//                    "Unsupported input tensor shape"
//            );
//        }
//
//        nchw = shape[1] == 3
//                && shape[2] == MODEL_SIZE
//                && shape[3] == MODEL_SIZE;
//
//        boolean nhwc = shape[1] == MODEL_SIZE
//                && shape[2] == MODEL_SIZE
//                && shape[3] == 3;
//
//        if (!nchw && !nhwc) {
//            throw new IllegalStateException(
//                    "Expected RGB input 160x160"
//            );
//        }
//
//        int cvType = getInputCvType();
//
//        if (nhwc) {
//            inputMat = new Mat(
//                    MODEL_SIZE,
//                    MODEL_SIZE,
//                    cvType,
//                    inputBuffer
//            );
//        } else {
//            bytePixels = new byte[
//                    MODEL_SIZE * MODEL_SIZE * 3
//                    ];
//
//            floatPixels = new float[
//                    MODEL_SIZE * MODEL_SIZE * 3
//                    ];
//        }
//
//        boxPaint.setStyle(Paint.Style.STROKE);
//        boxPaint.setAntiAlias(true);
//
//        textPaint.setStyle(Paint.Style.FILL);
//        textPaint.setAntiAlias(true);
//    }
//
//    @Override
//    public synchronized Object processFrame(
//            Mat frame,
//            long captureTimeNanos
//    ) {
//        if (model == null || frame.empty()) {
//            return null;
//        }
//
//        // FTC VisionProcessor обычно передаёт RGB.
//        Mat source = frame;
//
//        if (frame.channels() == 4) {
//            Imgproc.cvtColor(
//                    frame, rgb, Imgproc.COLOR_RGBA2RGB
//            );
//            source = rgb;
//        }
//
//        letterbox(source);
//
//        prepareInput();
//
//        outputBuffer.clear();
//
//        long start = System.nanoTime();
//
//        model.run(inputBuffer, outputBuffer);
//
//        inferenceTimeNanos =
//                System.nanoTime() - start;
//
//        outputBuffer.rewind();
//
//        detections = Collections.unmodifiableList(
//                parseOutput(frame.cols(), frame.rows())
//        );
//
//        return detections;
//    }
//
//    private ByteBuffer loadModel(String path)
//            throws IOException {
//
//        try (InputStream stream =
//                     context.getAssets().open(path);
//
//             ByteArrayOutputStream output =
//                     new ByteArrayOutputStream()) {
//
//            byte[] buffer = new byte[8192];
//
//            int count;
//
//            while ((count = stream.read(buffer)) != -1) {
//                output.write(buffer, 0, count);
//            }
//
//            byte[] modelBytes = output.toByteArray();
//
//            ByteBuffer result = ByteBuffer
//                    .allocateDirect(modelBytes.length)
//                    .order(ByteOrder.nativeOrder());
//
//            result.put(modelBytes);
//            result.rewind();
//
//            return result;
//        }
//    }
//
//    private void letterbox(Mat source) {
//
//        resizeScale = Math.min(
//                (double) MODEL_SIZE / source.cols(),
//                (double) MODEL_SIZE / source.rows()
//        );
//
//        int newWidth = (int) Math.round(
//                source.cols() * resizeScale
//        );
//
//        int newHeight = (int) Math.round(
//                source.rows() * resizeScale
//        );
//
//        padX = (MODEL_SIZE - newWidth) / 2;
//        padY = (MODEL_SIZE - newHeight) / 2;
//
//        Imgproc.resize(
//                source,
//                resized,
//                new Size(newWidth, newHeight),
//                0, 0,
//                Imgproc.INTER_LINEAR
//        );
//
//        Core.copyMakeBorder(
//                resized,
//                letterboxed,
//                padY,
//                MODEL_SIZE - newHeight - padY,
//                padX,
//                MODEL_SIZE - newWidth - padX,
//                Core.BORDER_CONSTANT,
//                new Scalar(114, 114, 114)
//        );
//    }
//
//    private int getInputCvType() {
//
//        DataType type = inputTensor.dataType();
//
//        if (type == DataType.INT8) {
//            return CvType.CV_8SC3;
//        }
//
//        if (type == DataType.UINT8) {
//            return CvType.CV_8UC3;
//        }
//
//        if (type == DataType.FLOAT32) {
//            return CvType.CV_32FC3;
//        }
//
//        throw new IllegalStateException(
//                "Unsupported input type: " + type
//        );
//    }
//
//    private void prepareInput() {
//
//        inputBuffer.clear();
//
//        Mat destination = nchw
//                ? converted : inputMat;
//
//        int cvType = getInputCvType();
//
//        if (inputTensor.dataType() == DataType.FLOAT32) {
//
//            letterboxed.convertTo(
//                    destination,
//                    cvType,
//                    1.0 / 255.0
//            );
//
//        } else {
//
//            float scale = inputTensor
//                    .quantizationParams().getScale();
//
//            int zeroPoint = inputTensor
//                    .quantizationParams().getZeroPoint();
//
//            if (scale <= 0) {
//                throw new IllegalStateException(
//                        "Invalid quantization scale"
//                );
//            }
//
//            letterboxed.convertTo(
//                    destination,
//                    cvType,
//                    1.0 / (255.0 * scale),
//                    zeroPoint
//            );
//        }
//
//        if (nchw) {
//            writeNchw();
//        }
//
//        inputBuffer.rewind();
//    }
//
//    private void writeNchw() {
//
//        int pixelCount = MODEL_SIZE * MODEL_SIZE;
//
//        if (inputTensor.dataType() == DataType.FLOAT32) {
//
//            converted.get(0, 0, floatPixels);
//
//            for (int c = 0; c < 3; c++) {
//                for (int p = 0; p < pixelCount; p++) {
//                    inputBuffer.putFloat(
//                            floatPixels[p * 3 + c]
//                    );
//                }
//            }
//
//        } else {
//
//            converted.get(0, 0, bytePixels);
//
//            for (int c = 0; c < 3; c++) {
//                for (int p = 0; p < pixelCount; p++) {
//                    inputBuffer.put(
//                            bytePixels[p * 3 + c]
//                    );
//                }
//            }
//        }
//    }
//
//    private float readOutputValue(int index) {
//
//        DataType type = outputTensor.dataType();
//
//        if (type == DataType.FLOAT32) {
//            return outputBuffer.getFloat(index * 4);
//        }
//
//        float scale = outputTensor
//                .quantizationParams().getScale();
//
//        int zeroPoint = outputTensor
//                .quantizationParams().getZeroPoint();
//
//        if (type == DataType.INT8) {
//            return (outputBuffer.get(index) - zeroPoint)
//                    * scale;
//        }
//
//        if (type == DataType.UINT8) {
//            return ((outputBuffer.get(index) & 0xFF)
//                    - zeroPoint) * scale;
//        }
//
//        throw new IllegalStateException(
//                "Unsupported output type: " + type
//        );
//    }
//
//    private List<Detection> parseOutput(
//            int imageWidth,
//            int imageHeight
//    ) {
//        List<Detection> result = new ArrayList<>();
//
//        int[] shape = outputTensor.shape();
//
//        // YOLO end-to-end output: [1, N, 6]
//        if (shape.length != 3
//                || shape[0] != 1
//                || shape[2] != 6) {
//
//            throw new IllegalStateException(
//                    "Expected YOLO output [1, N, 6]: "
//                            + java.util.Arrays.toString(shape)
//            );
//        }
//
//        int count = shape[1];
//
//        for (int i = 0; i < count; i++) {
//
//            int offset = i * 6;
//
//            float confidence =
//                    readOutputValue(offset + 4);
//
//            if (Float.isNaN(confidence)
//                    || confidence < CONFIDENCE_THRESHOLD) {
//                continue;
//            }
//
//            float x1 = readOutputValue(offset);
//            float y1 = readOutputValue(offset + 1);
//            float x2 = readOutputValue(offset + 2);
//            float y2 = readOutputValue(offset + 3);
//
//            int classId = Math.round(
//                    readOutputValue(offset + 5)
//            );
//
//            if (NORMALIZED_COORDINATES) {
//                x1 *= MODEL_SIZE;
//                y1 *= MODEL_SIZE;
//                x2 *= MODEL_SIZE;
//                y2 *= MODEL_SIZE;
//            }
//
//            x1 = (float) ((x1 - padX) / resizeScale);
//            y1 = (float) ((y1 - padY) / resizeScale);
//            x2 = (float) ((x2 - padX) / resizeScale);
//            y2 = (float) ((y2 - padY) / resizeScale);
//
//            x1 = clamp(x1, 0, imageWidth);
//            x2 = clamp(x2, 0, imageWidth);
//            y1 = clamp(y1, 0, imageHeight);
//            y2 = clamp(y2, 0, imageHeight);
//
//            if (x2 <= x1 || y2 <= y1) {
//                continue;
//            }
//
//            result.add(new Detection(
//                    x1, y1, x2, y2,
//                    confidence, classId
//            ));
//        }
//
//        return result;
//    }
//
//    @Override
//    public void onDrawFrame(
//            Canvas canvas,
//            int onscreenWidth,
//            int onscreenHeight,
//            float scaleBmpPxToCanvasPx,
//            float scaleCanvasDensity,
//            Object userContext
//    ) {
//        if (!(userContext instanceof List)) {
//            return;
//        }
//
//        List<?> frameDetections = (List<?>) userContext;
//
//        boxPaint.setStrokeWidth(
//                2 * scaleCanvasDensity
//        );
//
//        textPaint.setTextSize(
//                14 * scaleCanvasDensity
//        );
//
//        for (Object object : frameDetections) {
//
//            Detection detection = (Detection) object;
//
//            int color = getClassColor(detection.classId);
//
//            boxPaint.setColor(color);
//            textPaint.setColor(color);
//
//            float left = detection.x1
//                    * scaleBmpPxToCanvasPx;
//
//            float top = detection.y1
//                    * scaleBmpPxToCanvasPx;
//
//            float right = detection.x2
//                    * scaleBmpPxToCanvasPx;
//
//            float bottom = detection.y2
//                    * scaleBmpPxToCanvasPx;
//
//            canvas.drawRect(
//                    left, top, right, bottom,
//                    boxPaint
//            );
//
//            canvas.drawText(
//                    detection.classId + " "
//                            + Math.round(
//                            detection.confidence * 100
//                    ) + "%",
//                    left,
//                    Math.max(textPaint.getTextSize(), top - 4),
//                    textPaint
//            );
//        }
//    }
//
//    private int getClassColor(int classId) {
//
//        switch (classId) {
//            case 0:
//                return Color.YELLOW;
//            case 1:
//                return Color.RED;
//            case 2:
//                return Color.CYAN;
//            default:
//                return Color.WHITE;
//        }
//    }
//
//    private float clamp(float value, float min, float max) {
//        return Math.max(min, Math.min(max, value));
//    }
//
//    public List<Detection> getDetections() {
//        return detections;
//    }
//
//    public double getInferenceTimeMs() {
//        return inferenceTimeNanos / 1e6;
//    }
//
//    @Override
//    public synchronized void close() {
//
//        if (model != null) {
//            model.close();
//            model = null;
//        }
//
//        if (inputMat != null) {
//            inputMat.release();
//            inputMat = null;
//        }
//
//        resized.release();
//        letterboxed.release();
//        converted.release();
//        rgb.release();
//
//        detections = Collections.emptyList();
//    }
//
//    public static class Detection {
//
//        public final float x1, y1, x2, y2;
//        public final float confidence;
//        public final int classId;
//
//        public Detection(
//                float x1, float y1,
//                float x2, float y2,
//                float confidence,
//                int classId
//        ) {
//            this.x1 = x1;
//            this.y1 = y1;
//            this.x2 = x2;
//            this.y2 = y2;
//            this.confidence = confidence;
//            this.classId = classId;
//        }
//
//        public float getCenterX() {
//            return (x1 + x2) / 2f;
//        }
//
//        public float getCenterY() {
//            return (y1 + y2) / 2f;
//        }
//
//        public float getWidth() {
//            return x2 - x1;
//        }
//
//        public float getHeight() {
//            return y2 - y1;
//        }
//    }
//}
