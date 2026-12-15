# Control loop

```mermaid
flowchart LR
  A[Setpoint] --> B[PID controller]
  B --> C[Motor model]
  C --> D[Wheel motion]
  D --> E[Encoder]
  E --> B
```
