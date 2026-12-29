package org.firstinspires.ftc.teamcode.utils;

import com.qualcomm.robotcore.hardware.AnalogInput;

/**
 * Clasa cu functii utile.
 */
public class Util {
    /**
     * Aceasta functie primeste un {@code double} number si un {@code int} decimals.
     * Pastram din numar doar decimals zecimale.
     * @param number un numar
     * @param decimals numarul de zecimale pastrate
     * @return numarul in urma pastrarii zecimalelor
     */
    public static double truncate(double number, int decimals) {
        double power = Math.pow(10, decimals);
        return Math.round(number * power) / power;
    }

    public static double clamp(double value, double min, double max) {
        return Math.max(Math.min(value, max), min);
    }

    /**
     * Aceasta functie primeste valorile {@code double} value si {@code double} threshold. Verifica daca valoarea value trece de threshold.
     * @param value o valoare
     * @param threshold valoarea minima
     * @return value daca abs(value) > threshold sau 0 altfel
     */
    public static double applyThreshold(double value, double threshold) {
        if (Math.abs(value) > threshold) {
            return value;
        }
        return 0;
    }

    /**
     * Aceasta functie primeste coordonatele a trei puncte: <br>
     * Punctul de verificat: {@code double} x, {@code double} y <br>
     * Colturile dreptunghiului: {@code double} minX, {@code double} minY, {@code double} maxX si {@code double} maxY <br>
     * Verificam daca punctul se afla in dreptunghiul format de punctele min si max.
     * @param x coordonata x a punctului de verificat
     * @param y coordonata y a punctului de verificat
     * @param minX coordonata x a punctului minim
     * @param minY coordonata y a punctului minim
     * @param maxX coordonata x a punctului maxim
     * @param maxY coordonata y a punctului maxim
     * @return true daca punctul se afla in dreptunghi, false altfel.
     */
    public static boolean checkBoundingBox(double x, double y, double minX, double minY, double maxX, double maxY) {
        return minX <= x && x <= maxX && minY <= y && y <= maxY;
    }

    /**
     * Aceasta functie calculeaza valoarea unui encoder analogic
     * @param analogInput encoderul
     * @return valoarea encoderului raportat la voltaj [0,1]
     */
    public static double analogToPosition(AnalogInput analogInput) {
        return analogInput.getVoltage() / 3.3;
    }

    /**
     * Aceasta functie calculeaza o interpolare liniara a doua valori
     * @param a prima valoare
     * @param b a doua valoare
     * @param t proportia lui a
     * @return rezultatul interpolarii lui a cu b avand proportia t
     */
    public static double lerp(double a, double b, double t) {
        return a * t + b * (1 - t);
    }

    /**
     * Aceasta functie prelucreaza o valoare de unghi astfel incat sa fie intre -pi si pi
     * @param radians valoare unghiului in radiani
     * @return unghiul prelucrat
     */
    public static double angleWrap180(double radians) {
        while (radians > Math.PI) {
            radians -= 2 * Math.PI;
        }
        while (radians < -Math.PI) {
            radians += 2 * Math.PI;
        }
        return radians;
    }

    /**
     * Aceasta functie prelucreaza o valoare de unghi astfel incat sa fie intre -pi/2 si pi/2
     * @param radians valoare unghiului in radiani
     * @return unghiul prelucrat
     */
    public static double angleWrap90(double radians) {
        while (radians > Math.PI / 2) {
            radians -= Math.PI;
        }
        while (radians < -Math.PI / 2) {
            radians += Math.PI;
        }
        return radians;
    }
    /**
     * Aceasta functie verifica daca o valoare se afla intre min si max
     * @param min valoarea minima
     * @param max valoarea minima
     * @return true daca value se afla intre min si max si false daca nu
     */
    public static boolean Range(double value, double min, double max) {
        return (value >= min && value <= max);
    }

    public static double scaleGamepadInput(double input, double gamepadScalingPower) {
        return Math.pow(Math.abs(input), gamepadScalingPower) * Math.signum(input);
    }
}
