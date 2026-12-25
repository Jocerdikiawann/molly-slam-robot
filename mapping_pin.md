## Controller PIN
| Kabel | Pin GPIO | Description | Source | 
| -------- | -------- | -------- | -------- |
| STBY |  26 | Stand By (Untuk On/Off motor) | Motor Driver | 

### Motor Kiri:
| Kabel | Pin GPIO | Description | Source | 
| -------- | -------- | -------- | -------- |
| Kuning | 27 | Interupt | DC Motor |
| Putih | 17 | - | DC Motor|
| PWMB | 32 | Control | Motor Driver |
| BI2 | 33 | Control | Motor Driver |
| BI1 | 25 | Control | Motor Driver|

### Motor Kanan:
| Kabel | Pin GPIO | Description | Source | 
| -------- | -------- | -------- | -------- |
| Kuning | 23 | Interupt | DC Motor |
| Putih | 16 | Phase 2 | DC Motor|
| AI1 | 18 | Control | Motor Driver |
| AI2 | 19 | Control | Motor Driver |
| PWMA | 4 | Control | Motor Driver|

### IMU:
| Imu Source | Esp32 Pin | Description | 
| -------- | -------- | -------- |
| VCC | 5V (Wago 221) | Power |
| GND | GND (Wago 221) | Power | 
| SCL | 22 | Jalur Data I2C |
| SDA | 21 | Jalur Data I2C |

### Driver
| TB6612FNG | Motor | Description |
| -------- | -------- | -------- |
| AO1 | hitam |  motor kanan |
| AO2 | merah | motor kanan |
| BO1 | merah |  motor kiri (mirrored) |
| BO2 | hitam | motor kiri (mirrored) |

## Updated Table mapping using (YFrobot JGA25-370)
#### Kiri
| Kabel YFrobot | Sambungan |
|---|---|
| Merah | Terminal motor pada output `BO1` |
| Hitam | Terminal motor lainnya pada output `BO2` |
| Hijau | GND encoder |
| Biru | VCC encoder, sesuai tegangan yang didukung modul |
| Kuning | GPIO 27 — encoder A |
| Putih | GPIO 17 — encoder B |

#### kanan
| Kabel YFrobot | Sambungan |
|---|---|
| Merah | Terminal motor pada output `AO1` atau `AO2` |
| Hitam | Terminal motor lainnya pada output `AO1` atau `AO2` |
| Hijau | GND encoder |
| Biru | VCC encoder, sesuai tegangan yang didukung modul |
| Kuning | GPIO 23 — encoder A |
| Putih | GPIO 16 — encoder B |

