// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.wpilib.math.util;

import static org.junit.jupiter.api.Assertions.assertAll;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class ComplexTest {
  private static final double kEpsilon = 1e-12;

  private static void assertComplexEquals(double real, double imag, Complex actual) {
    assertAll(
        () -> assertEquals(real, actual.getReal(), kEpsilon, "real part of " + actual),
        () -> assertEquals(imag, actual.getImag(), kEpsilon, "imaginary part of " + actual));
  }

  @Test
  void testAccessors() {
    var z = new Complex(3.0, -4.0);
    assertEquals(3.0, z.getReal());
    assertEquals(-4.0, z.getImag());

    assertComplexEquals(0.0, 0.0, Complex.ZERO);
    assertComplexEquals(1.0, 0.0, Complex.ONE);
  }

  @Test
  void testPolar() {
    assertComplexEquals(1.0, Math.sqrt(3.0), Complex.polar(2.0, Math.PI / 3.0));
    assertComplexEquals(0.0, -3.0, Complex.polar(3.0, -Math.PI / 2.0));

    var z = Complex.polar(2.5, 0.7);
    assertEquals(2.5, z.abs(), kEpsilon);
    assertEquals(0.7, z.log().getImag(), kEpsilon);
  }

  @Test
  void testIsZero() {
    assertTrue(Complex.ZERO.isZero());
    assertTrue(new Complex(-0.0, -0.0).isZero());
    assertFalse(Complex.ONE.isZero());
    assertFalse(new Complex(0.0, 1e-300).isZero());
  }

  @Test
  void testNorms() {
    var z = new Complex(3.0, -4.0);
    assertEquals(5.0, z.abs());
    assertEquals(25.0, z.abs2());

    // abs() shouldn't overflow for large components
    assertEquals(5e300, new Complex(3e300, 4e300).abs(), 1e288);
  }

  @Test
  void testConjAndNegate() {
    var z = new Complex(3.0, -4.0);
    assertComplexEquals(3.0, 4.0, z.conj());
    assertComplexEquals(-3.0, 4.0, z.negate());
  }

  @Test
  void testArithmetic() {
    var z = new Complex(3.0, -4.0);
    var w = new Complex(-1.5, 2.0);

    assertComplexEquals(1.5, -2.0, z.plus(w));
    assertComplexEquals(5.0, -4.0, z.plus(2.0));
    assertComplexEquals(4.5, -6.0, z.minus(w));
    assertComplexEquals(1.0, -4.0, z.minus(2.0));
    assertComplexEquals(3.5, 12.0, z.times(w));
    assertComplexEquals(6.0, -8.0, z.times(2.0));
    assertComplexEquals(-2.0, 0.0, z.div(w));
    assertComplexEquals(1.5, -2.0, z.div(2.0));

    // i² = −1
    var i = new Complex(0.0, 1.0);
    assertComplexEquals(-1.0, 0.0, i.times(i));

    // z / z = 1
    assertComplexEquals(1.0, 0.0, w.div(w));
  }

  @Test
  void testSqrt() {
    assertComplexEquals(2.0, -1.0, new Complex(3.0, -4.0).sqrt());
    assertComplexEquals(0.0, 0.0, Complex.ZERO.sqrt());
    assertComplexEquals(3.0, 0.0, new Complex(9.0, 0.0).sqrt());

    // Branch cut along the negative real axis follows the sign of the imaginary part
    assertComplexEquals(0.0, 2.0, new Complex(-4.0, 0.0).sqrt());

    // Principal root has a nonnegative real part
    var w = new Complex(-1.5, -2.0);
    var wRoot = w.sqrt();
    assertTrue(wRoot.getReal() >= 0.0);
    assertComplexEquals(w.getReal(), w.getImag(), wRoot.times(wRoot));
  }

  @Test
  void testLog() {
    assertComplexEquals(1.6094379124341003, -0.9272952180016122, new Complex(3.0, -4.0).log());
    assertComplexEquals(0.0, 0.0, Complex.ONE.log());
    assertComplexEquals(0.0, Math.PI, new Complex(-1.0, 0.0).log());
    assertComplexEquals(0.0, Math.PI / 2.0, new Complex(0.0, 1.0).log());
  }

  @Test
  void testSinh() {
    assertComplexEquals(0.8860929093625314, 2.139040009980677, new Complex(-1.5, 2.0).sinh());
    assertComplexEquals(Math.sinh(2.0), 0.0, new Complex(2.0, 0.0).sinh());
    assertComplexEquals(0.0, Math.sin(2.0), new Complex(0.0, 2.0).sinh());
  }

  @Test
  void testAsin() {
    assertComplexEquals(-0.6065115181997547, 1.6224941488715938, new Complex(-1.5, 2.0).asin());
    assertComplexEquals(Math.PI / 6.0, 0.0, new Complex(0.5, 0.0).asin());
    assertComplexEquals(0.0, 0.0, Complex.ZERO.asin());
    assertComplexEquals(Math.PI / 2.0, 0.0, Complex.ONE.asin());
  }

  @Test
  void testAtanh() {
    assertComplexEquals(-0.22008968066202295, 1.2452579660726568, new Complex(-1.5, 2.0).atanh());
    assertComplexEquals(0.5493061443340549, 0.0, new Complex(0.5, 0.0).atanh());
    assertComplexEquals(0.0, 0.0, Complex.ZERO.atanh());
  }

  @Test
  void testEquals() {
    var z = new Complex(3.0, -4.0);

    assertEquals(z, new Complex(3.0, -4.0));
    assertEquals(z.hashCode(), new Complex(3.0, -4.0).hashCode());
    assertNotEquals(z, new Complex(3.0, 4.0));
    assertNotEquals(z, new Complex(3.0 + 1e-15, -4.0));
    assertNotEquals(z, "Complex(3.0, -4.0)");

    // −0.0 and 0.0 compare equal and hash equally
    var negativeZero = new Complex(-0.0, -0.0);
    assertEquals(Complex.ZERO, negativeZero);
    assertEquals(Complex.ZERO.hashCode(), negativeZero.hashCode());
  }

  @Test
  void testToString() {
    assertEquals("Complex(3.0, -4.0)", new Complex(3.0, -4.0).toString());
  }
}
