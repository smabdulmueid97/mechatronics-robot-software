# Sensor fusion flow

```mermaid
flowchart LR
  A[Gyro rate] --> C[Complementary filter]
  B[Accelerometer angle] --> C
  C --> D[Angle estimate]
  D --> E[Controller]
```
