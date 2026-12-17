// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.wpilib.math.util;

import java.util.Objects;

/** Immutable complex number. */
public final class Complex {
  /** The complex number 0 + 0i. */
  public static final Complex ZERO = new Complex(0.0, 0.0);

  /** The complex number 1 + 0i. */
  public static final Complex ONE = new Complex(1.0, 0.0);

  private final double m_real;
  private final double m_imag;

  /**
   * Constructs a complex number.
   *
   * @param real The real part.
   * @param imag The imaginary part.
   */
  public Complex(double real, double imag) {
    m_real = real;
    m_imag = imag;
  }

  /**
   * Constructs a complex number from polar form r(cos(θ) + i sin(θ)).
   *
   * @param r The magnitude.
   * @param theta The angle in radians.
   * @return The complex number.
   */
  public static Complex polar(double r, double theta) {
    return new Complex(r * Math.cos(theta), r * Math.sin(theta));
  }

  /**
   * Returns the real part.
   *
   * @return The real part.
   */
  public double getReal() {
    return m_real;
  }

  /**
   * Returns the imaginary part.
   *
   * @return The imaginary part.
   */
  public double getImag() {
    return m_imag;
  }

  /**
   * Returns true if both the real and imaginary parts are zero.
   *
   * @return True if both the real and imaginary parts are zero.
   */
  public boolean isZero() {
    return m_real == 0.0 && m_imag == 0.0;
  }

  /**
   * Returns |z|.
   *
   * @return |z|.
   */
  public double abs() {
    return Math.hypot(m_real, m_imag);
  }

  /**
   * Returns |z|².
   *
   * @return |z|².
   */
  public double abs2() {
    return m_real * m_real + m_imag * m_imag;
  }

  /**
   * Returns the complex conjugate.
   *
   * @return The complex conjugate.
   */
  public Complex conj() {
    return new Complex(m_real, -m_imag);
  }

  /**
   * Returns −z.
   *
   * @return −z.
   */
  public Complex negate() {
    return new Complex(-m_real, -m_imag);
  }

  /**
   * Returns z + other.
   *
   * @param other The addend.
   * @return z + other.
   */
  public Complex plus(Complex other) {
    return new Complex(m_real + other.m_real, m_imag + other.m_imag);
  }

  /**
   * Returns z + s.
   *
   * @param s The real addend.
   * @return z + s.
   */
  public Complex plus(double s) {
    return new Complex(m_real + s, m_imag);
  }

  /**
   * Returns z − other.
   *
   * @param other The subtrahend.
   * @return z − other.
   */
  public Complex minus(Complex other) {
    return new Complex(m_real - other.m_real, m_imag - other.m_imag);
  }

  /**
   * Returns z − s.
   *
   * @param s The real subtrahend.
   * @return z − s.
   */
  public Complex minus(double s) {
    return new Complex(m_real - s, m_imag);
  }

  /**
   * Returns z · other.
   *
   * @param other The multiplier.
   * @return z · other.
   */
  public Complex times(Complex other) {
    return new Complex(
        m_real * other.m_real - m_imag * other.m_imag,
        m_real * other.m_imag + m_imag * other.m_real);
  }

  /**
   * Returns z · s.
   *
   * @param s The real multiplier.
   * @return z · s.
   */
  public Complex times(double s) {
    return new Complex(m_real * s, m_imag * s);
  }

  /**
   * Returns z / other.
   *
   * @param other The divisor.
   * @return z / other.
   */
  public Complex div(Complex other) {
    double d = other.abs2();
    return new Complex(
        (m_real * other.m_real + m_imag * other.m_imag) / d,
        (m_imag * other.m_real - m_real * other.m_imag) / d);
  }

  /**
   * Returns z / s.
   *
   * @param s The real divisor.
   * @return z / s.
   */
  public Complex div(double s) {
    return new Complex(m_real / s, m_imag / s);
  }

  /**
   * Returns the principal square root, which has a nonnegative real part.
   *
   * @return The principal square root.
   */
  public Complex sqrt() {
    if (isZero()) {
      return ZERO;
    }

    double r = abs();
    double sign = m_imag >= 0.0 ? 1.0 : -1.0;
    return new Complex(Math.sqrt(0.5 * (r + m_real)), sign * Math.sqrt(0.5 * (r - m_real)));
  }

  /**
   * Returns the principal natural logarithm, which has an imaginary part in (−π, π].
   *
   * @return The principal natural logarithm.
   */
  public Complex log() {
    return new Complex(Math.log(abs()), Math.atan2(m_imag, m_real));
  }

  /**
   * Returns the hyperbolic sine.
   *
   * @return The hyperbolic sine.
   */
  public Complex sinh() {
    return new Complex(Math.sinh(m_real) * Math.cos(m_imag), Math.cosh(m_real) * Math.sin(m_imag));
  }

  /**
   * Returns the principal inverse sine −i log(iz + √(1 − z²)).
   *
   * @return The principal inverse sine.
   */
  public Complex asin() {
    var l = new Complex(-m_imag, m_real).plus(ONE.minus(times(this)).sqrt()).log();
    return new Complex(l.m_imag, -l.m_real);
  }

  /**
   * Returns the principal inverse hyperbolic tangent ½ log((1 + z)/(1 − z)).
   *
   * @return The principal inverse hyperbolic tangent.
   */
  public Complex atanh() {
    var num = new Complex(1.0 + m_real, m_imag);
    var den = new Complex(1.0 - m_real, -m_imag);
    return num.div(den).log().times(0.5);
  }

  @Override
  public String toString() {
    return String.format("Complex(%s, %s)", m_real, m_imag);
  }

  /**
   * Checks equality between this Complex and another object. Both parts are compared exactly.
   *
   * @param obj The other object.
   * @return Whether the two objects are equal or not.
   */
  @Override
  public boolean equals(Object obj) {
    return obj instanceof Complex other && m_real == other.m_real && m_imag == other.m_imag;
  }

  @Override
  public int hashCode() {
    // Adding 0.0 maps −0.0 to 0.0 so values that compare equal hash equally
    return Objects.hash(m_real + 0.0, m_imag + 0.0);
  }
}
