/*
* MIT License
*
* Copyright (c) 2026 Bear Metal
*
* Permission is hereby granted, free of charge, to any person obtaining a copy
* of this software and associated documentation files (the "Software"), to deal
* in the Software without restriction, including without limitation the rights
* to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
* copies of the Software, and to permit persons to whom the Software is
* furnished to do so, subject to the following conditions:
*
* The above copyright notice and this permission notice shall be included in all
* copies or substantial portions of the Software.
*
* THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
* IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
* FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
* AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
* LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
* OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
* SOFTWARE.
*/
package org.tahomarobotics.robot.util;

public class AverageBuffer {
  private final int capacity;
  private double[] elements;

  public AverageBuffer(int capacity) {
    super();
    this.capacity = capacity;
    this.elements = new double[capacity];
  }

  public void add(double item) {
    // Shift elements to the left
    for (int i = 0; i < capacity - 1; i++) {
      elements[i] = elements[i + 1];
    }

    // Add the new item at the end
    elements[capacity - 1] = item;
  }

  public double getAverage() {
    double total = 0;
    for (double item : elements) {
      total += item;
    }
    return total / capacity;
  }

  public double getLast() {
    return elements[capacity - 1];
  }
}
