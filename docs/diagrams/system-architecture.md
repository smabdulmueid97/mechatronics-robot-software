# System architecture

```mermaid
flowchart TD
  A[Sensors] --> B[Embedded board]
  B --> C[State estimate]
  C --> D[Planner]
  D --> E[Controller]
  E --> F[Motor driver]
  F --> G[Motors]
```
