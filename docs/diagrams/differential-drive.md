# Differential drive

```mermaid
flowchart TD
  A[Left wheel distance] --> C[Odometry]
  B[Right wheel distance] --> C
  C --> D[Pose x y theta]
```
