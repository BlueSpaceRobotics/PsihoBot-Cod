package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.utils.Vector2;

import java.util.HashMap;
import java.util.Map;
import java.util.Vector;

class QuinticSpline {
    private final Vector<Vector2> pointVector = new Vector<>();
    private final Vector<Double> knotVector = new Vector<>();
    private final Map<String, Double> deBoorCache = new HashMap<>();

    private void computeKnotVector() {
        deBoorCache.clear();
        while (knotVector.size() - 6 > pointVector.size()) {
            knotVector.remove(0);
        }
        while (knotVector.size() - 6 < pointVector.size()) {
            knotVector.add((double) 0);
        }
        int knotVectorSize = knotVector.size();
        for (int i = 0; i < knotVectorSize; i++) {
            knotVector.set(i, (double) i / (knotVectorSize - 1));
        }
        for (int i = 0; i < 6; i++) {
            knotVector.set(i, (double) 0);
        }
        for (int i = knotVectorSize - 1; i >= knotVectorSize - 6; i--) {
            knotVector.set(i, (double) 1);
        }
    }

    public void addPoint(Vector2 point, int index) {
        pointVector.insertElementAt(point, index);
        computeKnotVector();
    }

    public void addPoint(Vector2 point) {
        addPoint(point, pointVector.size());
    }

    public void removePoint(int index) {
        pointVector.remove(index);
        computeKnotVector();
    }

    public void removePoint() {
        removePoint(pointVector.size() - 1);
    }

    public Vector2 getPosition(double t) {
        int n = pointVector.size();
        Vector2 position = new Vector2(0, 0);
        for (int i = 0; i < n; i++) {
            Vector2 point = pointVector.get(i);
            position = Vector2.add(position, Vector2.mul(point, deBoor(i, 5, t)));
        }
        return position;
    }

    private double deBoor(int i, int k, double t) {
        String key = i + "," + k + "," + t;
        if (deBoorCache.containsKey(key)) {
            return deBoorCache.get(key);
        }
        double result;
        if (k == 0) {
            result = (knotVector.get(i) <= t && t < knotVector.get(i + 1)) ? 1 : 0;
        } else {
            double v1 = t - knotVector.get(i);
            double v2 = knotVector.get(i + k) - knotVector.get(i);
            double v3 = knotVector.get(i + k + 1) - t;
            double v4 = knotVector.get(i + k + 1) - knotVector.get(i + 1);
            double alpha = v1 / v2;
            double beta = v3 / v4;
            double firstTerm = 0;
            double secondTerm = 0;
            if (v1 != 0 && v2 != 0) {
                firstTerm = alpha * deBoor(i, k - 1, t);
            }
            if (v3 != 0 && v4 != 0) {
                secondTerm = beta * deBoor(i + 1, k - 1, t);
            }
            result = firstTerm + secondTerm;
        }
        deBoorCache.put(key, result);
        return result;
    }
}
