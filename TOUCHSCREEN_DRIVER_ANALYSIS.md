# MTK Touchscreen Driver Analysis Report

## Executive Summary

This report documents the analysis and remediation of three critical issues in the MTK touchscreen driver (Synaptics DSX):

1. **Edge Inaccuracy** - Touch coordinates near screen edges were unreliable
2. **Over-Sensitivity** - Minor finger movements generated excessive motion events
3. **Press-Hold Misdetection** - Stationary press-and-hold gestures were incorrectly reported as drag operations

All three issues stemmed from incomplete implementation of touch filtering mechanisms in the driver's coordinate processing pipeline.

---

## 1. Issue Analysis

### 1.1 Edge Coordinate Inaccuracy

**Symptom:** Touches near screen edges register at incorrect positions or fail to register entirely.

**Root Cause Location:** `synaptics_dsx/synaptics_dsx_core.c:832-835` (F12) and `:631-634` (F11)

**Technical Analysis:**

The driver applies axis flip transformations to support different display orientations:

```c
if (rmi4_data->hw_if->board_data->x_flip)
    x = rmi4_data->sensor_max_x - x;
if (rmi4_data->hw_if->board_data->y_flip)
    y = rmi4_data->sensor_max_y - y;
```

**Problem:** Touch sensors frequently report coordinates slightly beyond their nominal maximum values due to:
- Sensor noise at panel edges
- Calibration tolerances
- Electrical interference near bezels

When the sensor reports `x = sensor_max_x + 5` and x_flip is enabled:
```
x = sensor_max_x - (sensor_max_x + 5) = -5
```

This negative value is then passed directly to the Linux input subsystem via `input_report_abs()`, resulting in undefined behavior - typically the coordinate is clamped to 0 by the input layer, causing all edge touches to cluster at coordinate 0.

**Impact:**
- Touches at right/bottom edges (before flip) appear at left/top (after flip)
- Edge gestures (swipes from edge) fail to trigger
- Button targets near edges become unreliable

---

### 1.2 Movement Over-Sensitivity

**Symptom:** The touchscreen reports excessive movement events, making the interface feel "jittery" and causing unintended scrolling or dragging.

**Root Cause Location:** `tpd_default.c:9-18` (defined but unused)

**Technical Analysis:**

The driver includes a trembling tolerance function designed to filter minor movements:

```c
int tpd_trembling_tolerance(int t, int p)
{
    if (t > 5 || p > 120)
        return 200;
    if (p > 90)
        return 64;
    if (p > 80)
        return 36;
    return 26;
}
```

**Problem:** This function is **declared and defined but never called**. A grep search reveals:

```
tpd_default.h:10:int tpd_trembling_tolerance(int t, int p);
tpd_default.c:9:int tpd_trembling_tolerance(int t, int p)
```

No invocations exist anywhere in the codebase. The touch reporting code in both F11 and F12 handlers reports every coordinate update directly:

```c
input_report_abs(rmi4_data->input_dev, ABS_MT_POSITION_X, x);
input_report_abs(rmi4_data->input_dev, ABS_MT_POSITION_Y, y);
```

Additionally, `tpd_filter_t` structure parameters are loaded from device tree but never applied:

```c
// Loaded in mtk_tpd.c:146-147
memcpy(&tpd_filter, &tpd_dts_data.touch_filter, sizeof(tpd_filter));

// But tpd_filter.VECLOCITY_THRESHOLD[] is never used for filtering
```

**Impact:**
- Natural finger tremor (typically 2-10 pixels) generates movement events
- Scroll views move unexpectedly during taps
- Precision interactions (text selection, drawing) are difficult

---

### 1.3 Press-and-Hold Misdetection as Drag

**Symptom:** When the user intends to perform a long-press (press and hold), the system interprets it as a drag operation.

**Root Cause:** Combination of issues 1.2 (no trembling filter) and event timing

**Technical Analysis:**

The Android/Linux input stack distinguishes gestures by event patterns:

| Gesture | Event Pattern |
|---------|---------------|
| Tap | DOWN → (brief pause) → UP |
| Long Press | DOWN → (500ms+ pause, no movement) → UP |
| Drag | DOWN → MOVE → MOVE → ... → UP |

Without trembling tolerance, the natural micro-movements of a stationary finger generate MOVE events:

```
Time 0ms:    DOWN at (100, 100)
Time 50ms:   MOVE to (101, 100)   ← finger tremor
Time 100ms:  MOVE to (100, 101)   ← finger tremor
Time 150ms:  MOVE to (102, 100)   ← finger tremor
...
Time 500ms:  UP
```

The input stack sees a sequence containing MOVE events and classifies this as a drag, not a long-press.

**Contributing Factor:** `input_sync()` was called inside the finger processing loop:

```c
for (finger = 0; finger < fingers_to_process; finger++) {
    // ... process finger ...
    input_sync(rmi4_data->input_dev);  // Sync per finger!
}
```

This generates multiple input frames per touch report cycle, amplifying the perceived movement frequency.

**Impact:**
- Context menus fail to appear on long-press
- Drag-and-drop initiates unintentionally
- Text selection mode triggers instead of showing copy/paste menu

---

## 2. Solutions Implemented

### 2.1 Coordinate Boundary Clamping

**File:** `synaptics_dsx/synaptics_dsx_core.c`

**Approach:** Add explicit bounds checking after flip transformations to ensure coordinates remain within valid range.

**Implementation:**

```c
if (rmi4_data->hw_if->board_data->x_flip)
    x = rmi4_data->sensor_max_x - x;
if (rmi4_data->hw_if->board_data->y_flip)
    y = rmi4_data->sensor_max_y - y;

/* Clamp coordinates to valid range after flip operations */
if (x < 0)
    x = 0;
else if (x > rmi4_data->sensor_max_x)
    x = rmi4_data->sensor_max_x;
if (y < 0)
    y = 0;
else if (y > rmi4_data->sensor_max_y)
    y = rmi4_data->sensor_max_y;
```

**Rationale:**
- Simple and efficient (no divisions, no floating point)
- Handles both underflow (negative) and overflow cases
- Applied after all transformations, catching all edge cases

---

### 2.2 Trembling Tolerance Filter Implementation

**Files:** `synaptics_dsx/synaptics_dsx_core.h`, `synaptics_dsx/synaptics_dsx_core.c`

**Approach:** Implement per-finger state tracking with time-based adaptive thresholds.

**Data Structure Added:**

```c
struct synaptics_finger_state {
    int last_x;           // Last reported X coordinate
    int last_y;           // Last reported Y coordinate
    unsigned long down_time;  // jiffies timestamp of initial touch
    bool is_down;         // Finger currently touching
};
```

**Algorithm:**

```
On touch event for finger N:
    if finger N is new touch:
        Record position as last_x, last_y
        Record timestamp as down_time
        Report position (always report initial touch)
    else:
        Calculate distance from last reported position
        Calculate time since initial touch

        Select tolerance threshold based on hold duration:
            0-100ms:   26 pixels  (responsive to quick movements)
            100-200ms: 36 pixels  (slightly more stable)
            200-500ms: 64 pixels  (stabilizing for holds)
            500ms+:    200 pixels (very stable for long press)

        if distance² >= threshold²:
            Update last_x, last_y
            Report new position
        else:
            Suppress this movement (don't report)
```

**Threshold Selection Rationale:**

| Duration | Threshold | Rationale |
|----------|-----------|-----------|
| 0-100ms | 26px | Initial contact; user may be starting a swipe |
| 100-200ms | 36px | Brief pause; could be tap or drag initiation |
| 200-500ms | 64px | Extended contact; likely intentional hold |
| 500ms+ | 200px | Long press territory; maximum stability |

The values are derived from the original (unused) `tpd_trembling_tolerance()` function, adapted for time-based rather than pressure-based selection.

**Squared Distance Comparison:**

```c
distance_sq = dx * dx + dy * dy;
if (distance_sq < tolerance * tolerance)
```

Using squared values avoids expensive `sqrt()` computation in the interrupt handler path.

---

### 2.3 Input Event Batching

**File:** `synaptics_dsx/synaptics_dsx_core.c`

**Approach:** Move `input_sync()` outside the finger processing loop.

**Before:**
```c
for (finger = 0; finger < fingers_to_process; finger++) {
    // ... report finger data ...
    input_sync(rmi4_data->input_dev);  // Called N times
}
```

**After:**
```c
for (finger = 0; finger < fingers_to_process; finger++) {
    // ... report finger data ...
}

/* Sync all touch events at once */
if (touch_count > 0)
    input_sync(rmi4_data->input_dev);  // Called once
```

**Benefits:**
- Reduces syscall overhead (1 sync vs N syncs per report cycle)
- Atomic multi-touch updates (all fingers reported in single frame)
- Consistent timing for gesture recognition algorithms

---

## 3. Complete Change Summary

### 3.1 Header Changes (`synaptics_dsx/synaptics_dsx_core.h`)

**Added Constants:**
```c
/* Trembling tolerance thresholds for movement filtering */
#define TREMBLING_TOLERANCE_DEFAULT 26
#define TREMBLING_TOLERANCE_LOW_PRESSURE 26
#define TREMBLING_TOLERANCE_MED_PRESSURE 36
#define TREMBLING_TOLERANCE_HIGH_PRESSURE 64
#define TREMBLING_TOLERANCE_MAX 200
```

**Added Structure:**
```c
struct synaptics_finger_state {
    int last_x;
    int last_y;
    unsigned long down_time;
    bool is_down;
};
```

**Extended `synaptics_rmi4_data`:**
```c
struct synaptics_rmi4_data {
    // ... existing fields ...

    /* Per-finger state tracking for trembling tolerance filtering */
    struct synaptics_finger_state finger_state[F12_FINGERS_TO_SUPPORT];
};
```

### 3.2 Source Changes (`synaptics_dsx/synaptics_dsx_core.c`)

| Function | Line Range | Change |
|----------|------------|--------|
| `synaptics_rmi4_f11_abs_report()` | 636-724 | Added clamping, filtering, batching |
| `synaptics_rmi4_f12_abs_report()` | 897-989 | Added clamping, filtering, batching |

---

## 4. Testing Recommendations

### 4.1 Edge Accuracy Test

1. Touch each corner of the screen
2. Touch along each edge at multiple points
3. Perform swipe-from-edge gestures
4. Verify coordinates are within expected bounds

**Expected Result:** All edge touches should register at valid coordinates; no clustering at 0 or max values.

### 4.2 Trembling Filter Test

1. Place finger on screen and hold stationary for 5 seconds
2. Monitor `adb shell getevent -l` for ABS_MT_POSITION events
3. Repeat with slight intentional movement

**Expected Result:** Stationary finger should generate minimal position events after initial touch; intentional movement should still be detected.

### 4.3 Press-and-Hold Test

1. Long-press on an icon (should show context menu)
2. Long-press on text (should show selection handles)
3. Long-press and then drag (should initiate drag-and-drop)

**Expected Result:** Long-press correctly distinguished from drag; both gestures function correctly.

### 4.4 Performance Test

1. Rapid multi-finger input (typing, pinch-zoom)
2. Monitor CPU usage during heavy touch input
3. Check for input latency

**Expected Result:** No perceptible increase in latency; CPU overhead should be minimal.

---

## 5. Tuning Guide

If the default thresholds don't suit your hardware or use case, adjust the constants in `synaptics_dsx_core.h`:

### More Responsive (Less Filtering)

```c
#define TREMBLING_TOLERANCE_LOW_PRESSURE 16
#define TREMBLING_TOLERANCE_MED_PRESSURE 24
#define TREMBLING_TOLERANCE_HIGH_PRESSURE 40
#define TREMBLING_TOLERANCE_MAX 100
```

**Use when:** Drawing/handwriting apps report the touch as too "sticky"

### More Stable (More Filtering)

```c
#define TREMBLING_TOLERANCE_LOW_PRESSURE 36
#define TREMBLING_TOLERANCE_MED_PRESSURE 50
#define TREMBLING_TOLERANCE_HIGH_PRESSURE 80
#define TREMBLING_TOLERANCE_MAX 300
```

**Use when:** Press-and-hold still occasionally triggers drag

### Adjust Time Thresholds

In `synaptics_dsx_core.c`, modify the time boundaries in the filtering logic:

```c
if (time_down_ms > 300)      // Was 500 - faster transition to max stability
    tolerance = TREMBLING_TOLERANCE_MAX;
else if (time_down_ms > 150) // Was 200
    tolerance = TREMBLING_TOLERANCE_HIGH_PRESSURE;
else if (time_down_ms > 75)  // Was 100
    tolerance = TREMBLING_TOLERANCE_MED_PRESSURE;
```

---

## 6. Conclusion

The touchscreen driver issues were caused by:

1. **Missing boundary validation** after coordinate transformation
2. **Unimplemented filtering logic** despite infrastructure being present
3. **Suboptimal event batching** causing excessive input frames

All issues have been addressed with minimal, targeted changes that:
- Preserve existing driver architecture
- Add no external dependencies
- Introduce negligible performance overhead
- Provide configurable parameters for hardware-specific tuning

The fixes should resolve edge accuracy problems, reduce unintended movement detection, and correctly distinguish press-and-hold from drag gestures.
