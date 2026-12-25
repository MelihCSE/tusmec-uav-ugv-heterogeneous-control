# İHA ve İKA Entegrasyonu — Heterojen Sürü Koordinasyonu

ArduPilot SITL simülasyon ortamında C dili ve MAVLink v2 protokolü kullanılarak geliştirilen, araç tipinden ve araç sayısından bağımsız **heterojen (N İHA + M İKA) sürü koordinasyon yazılımı**.

---

## 1. Proje Mimarisi

* **`config/`**: Araç listesi, yetenekler (`AERIAL_SCAN`, `GROUND_REACH`), tarama sahası ölçüleri ve hedef koordinatlarını içeren JSON yapılandırma dosyaları (`mission.json`).
* **`docs/`**: Teknik değerlendirme raporu (`teknik_rapor.pdf`), donanım şemaları ve görseller.
* **`include/`**: Modüler C başlık dosyaları (`vehicle.h`, `coordinator.h`, `planner.h`, `assigner.h`, `task.h`, `config.h`, `logger.h`, `mavlink_helper.h`, `net_tcp.h`, `cJSON.h`) ve **`git submodule`** olarak bağlı resmi MAVLink v2 C kütüphanesi (`include/mavlink/c_library_v2`).
* **`params/`**: ArduCopter ve ArduRover için referans parametre dosyaları (`uav.params`, `ugv.params`).
* **`simulation/`**: Çok araçlı ArduPilot SITL Docker (`Dockerfile`), parametrik başlatma/durdurma (`start_sitl.sh`, `stop_sitl.sh`) ve CSV test logları (`logs/telemetry.csv`, `logs/events.csv`).
* **`src/`**: Polimorfik araç sürücüleri (`uav.c`, `ugv.c`, `vehicle.c`), Boustrophedon alan bölme planlayıcısı (`planner.c`), Macar (*Hungarian*) görev atama (`assigner.c`), görev kuyruğu (`task.c`), JSON yükleyici (`config.c`), CSV kayıt modülü (`logger.c`), MAVLink/TCP katmanı (`mavlink_helper.c`, `net_tcp.c`) ve ana koordinatör (`coordinator.c`, `main.c`).
* **`tests/`**: Planlayıcı, Macar algoritması ve görev devri için birim test paketi (`test_suite.c`).

---

## 2. Donanım Bileşenleri ve Bağlantı Şemaları

### 2.1 Referans Donanım Bileşen Listesi (ArduPilot Uyumlu Platform)

> *Not: Bu liste ArduPilot/MAVLink v2 mimarisine uyumlu standart gerçek saha bileşenlerini ele alır. Gerçek donanıma erişim sağlandığında bu bölüme ekleme yapılabilir.*

#### İnsansız Hava Aracı (İHA — Quadcopter Referans Mimari) - (ArduCopter - Standart)
| Alt Sistem | Örnek Bileşen | Arayüz / Protokol | Görevi |
| :--- | :--- | :--- | :--- |
| **Uçuş Kontrol Kartı (FC)** | Pixhawk 6C / Cube Orange+ (STM32H7, ArduCopter) | UART, I2C, CAN, PWM/DShot | Stabilizasyon, EKF3 navigasyon, MAVLink v2 |
| **Görev Bilgisayarı** | Raspberry Pi 5 / NVIDIA Jetson Orin Nano | UART (TELEM2) / Ethernet | Heterojen sürü koordinatör yazılımı |
| **İtki Sistemi** | 4× Fırçasız Motor (ör. 920 KV) + 4× 40A BLHeli ESC + 10" Pervane | PWM / DShot600 | Kaldırma ve 6-DOF manevra |
| **Güç Sistemi** | 4S–6S LiPo Batarya + PM07 Güç Modülü (PDB + Akım/Voltaj Sensörü) | Analog / I2C (SMBus) | Regüle 5 V aviyonik güç + `SYS_STATUS` batarya ölçümü |
| **Konumlandırma (GNSS)** | Here3+ / u-blox M9N GNSS + Harici Pusula | UAVCAN / UART + I2C | 3D GPS Fix (`fix_type >= 3`), baş açısı |
| **Telemetri & RC** | SiK 433/915 MHz veya Herelink Veri Linki + SBUS RC Alıcı | UART (TELEM1) / SBUS | YKİ (QGC) telemetri bağlantısı ve güvenlik devralma |

```mermaid
graph TD
  BATTERY["LiPo Batarya (4S/6S)"] --> POWER_MODULE["Güç Modülü (PDB + Akım/Voltaj)"]
  POWER_MODULE -->|"5V Regüle"| FLIGHT_CONTROLLER["Uçuş Kontrol Kartı (Pixhawk / Cube)"]
  POWER_MODULE -->|"Yüksek Akım"| ESC["ESC x4"]
  FLIGHT_CONTROLLER -->|"PWM / DShot"| ESC
  ESC --> MOTOR["Fırçasız Motor x4"]
  GPS["GNSS + Pusula (M9N / Here3+)"] <-->|"UART / CAN + I2C"| FLIGHT_CONTROLLER
  RC["RC Alıcı (SBUS)"] --> FLIGHT_CONTROLLER
  COMPANION["Görev Bilgisayarı (Koordinatör)"] <-->|"UART / Ethernet - MAVLink v2"| FLIGHT_CONTROLLER
  TELEMETRY["Telemetri Modülü (SiK / Herelink)"] <-->|"UART - MAVLink v2"| FLIGHT_CONTROLLER
  TELEMETRY <-.->|"RF Link - MAVLink v2"| GCS["Yer Kontrol İstasyonu (QGC)"]
```

#### İnsansız Kara Aracı (İKA — Diferansiyel Sürüş Referans Mimari) - (ArduRover - Standart)
| Alt Sistem | Örnek Bileşen | Arayüz / Protokol | Görevi |
| :--- | :--- | :--- | :--- |
| **Kontrol Kartı** | Pixhawk 6C / Cube Orange+ (ArduRover) | UART, I2C, PWM, Digital I/O | Otonom sürüş, GPS waypoint takibi |
| **Sürüş & Tahrik** | 2× Redüktörlü DC/BLDC Motor + Çift Kanal Motor Sürücü (ör. Sabertooth / Roboteq) | PWM / CAN | Diferansiyel (*skid-steer*) tahrik |
| **Odometri & Algılama** | Tekerlek Enkoderleri + u-blox M9N GNSS + 2D LiDAR (opsiyonel) | Digital I/O, UART, USB | Hız/konum kestirimi ve engel algılama |
| **Güç & Güvenlik** | 24 V LiFePO4 / LiPo Batarya + İzole 5 V BEC + Donanımsal Acil Durdurma (E-Stop) | İzole Güç Hattı | Motor gürültüsünden yalıtılmış elektronik besleme |
| **İletişim** | SiK / Wi-Fi / Mesh RF Telemetri Modülü | UART (MAVLink v2) | Koordinatör ve QGC ile haberleşme |

```mermaid
graph TD
  BATTERY["Ana Batarya"] -->|"5V İzole"| BEC["BEC Regülatör"]
  BATTERY -->|"Yüksek Akım (E-Stop)"| MOTOR_DRIVER["Çift Kanal Motor Sürücü"]
  BEC -->|"5V"| MCU["Kontrol Kartı (ArduRover)"]
  MCU -->|"PWM / CAN"| MOTOR_DRIVER
  MOTOR_DRIVER --> L_MOTOR["Sol Motor"]
  MOTOR_DRIVER --> R_MOTOR["Sağ Motor"]
  L_MOTOR --> ENCODER["Tekerlek Enkoderleri"]
  R_MOTOR --> ENCODER
  ENCODER -->|"Digital I/O"| MCU
  GPS["GNSS + Pusula"] <-->|"UART & I2C"| MCU
  TELEMETRY["Telemetri Modülü"] <-->|"UART - MAVLink v2"| MCU
  TELEMETRY <-.->|"RF Link - MAVLink v2"| GCS["Yer Kontrol İstasyonu (QGC)"]
```

---

## 3. Simülasyon Ortamı, Kurulum ve Çalıştırma

### 3.1 Kullanılan Araçlar ve Sürümler
| Bileşen | Sürüm / Kaynak | Not |
| :--- | :--- | :--- |
| **İşletim Sistemi** | macOS (Apple Silicon / Intel) veya Ubuntu 22.04+ Linux | Docker (`linux/amd64` uyumlu) |
| **Derleyici** | `clang` (macOS) / `gcc` (Linux) + `make` | `-Wall -Wextra -O2` |
| **ArduPilot SITL** | Resmi `ArduCopter` & `ArduRover` (`stable`, `SITL_x86_64_linux_gnu`) | `simulation/Dockerfile` ile `--defaults copter.parm / rover.parm` otomatik yüklenir |
| **MAVLink C Kütüphanesi** | `mavlink/c_library_v2` (git submodule) | `include/mavlink/c_library_v2` |
| **JSON Ayrıştırıcı** | `DaveGamble/cJSON` | `include/cJSON.h`, `src/cJSON.c` |
| **Yer Kontrol İstasyonu** | QGroundControl v4.x | TCP portları (`5760`, `5770`, `5780`, `5790`) |

### 3.2 Projeyi Klonlama ve Derleme
MAVLink kütüphanesi `git submodule` olarak bağlı olduğu için `--recurse-submodules` ile klonlanır:
```bash
git clone --recurse-submodules https://github.com/MelihCSE/tusmec-uav-ugv-heterogeneous-control.git
cd tusmec-uav-ugv-heterogeneous-control
make clean && make
make test   # Birim testlerini çalıştırır (5/5)
```

### 3.3 Çok Araçlı Simülasyonu Başlatma (ArduPilot SITL + Docker)
`simulation/start_sitl.sh` betiği, ilk çalıştırmada `simulation/Dockerfile` üzerinden imajı bir kez oluşturur (resmi `copter.parm` ve `rover.parm` parametre dosyaları dahil) ve istenen sayıda İHA + İKA konteynerini tek komutla çağırır:

```bash
# Örnek 1: 1 İHA + 2 İKA başlatma
./simulation/start_sitl.sh 1 2

# Örnek 2: 2 İHA + 2 İKA başlatma
./simulation/start_sitl.sh 2 2

# Tüm simülasyon konteynerlerini durdurma ve temizleme
./simulation/stop_sitl.sh
```

**Otomatik Port ve Kimlik Planı (`Instance N`):**
| Araç Sırası (`N`) | `SYSID` | QGroundControl Portu | Koordinatör (`mission_app`) Portu |
| :-: | :-: | :-: | :-: |
| `0` | `1` | `127.0.0.1:5760` | `127.0.0.1:5762` |
| `1` | `2` | `127.0.0.1:5770` | `127.0.0.1:5772` |
| `2` | `3` | `127.0.0.1:5780` | `127.0.0.1:5782` |
| `3` | `4` | `127.0.0.1:5790` | `127.0.0.1:5792` |

### 3.4 QGroundControl Ayarları ve Uygulamayı Çalıştırma
1. QGroundControl içinde **Application Settings → Comm Links → Add** menüsünden kullanılacak araç sayısı kadar **TCP** bağlantısı eklenir (`127.0.0.1`, portlar: `5760`, `5770`, `5780`, `5790`; *Automatically Connect on Start* işaretli).
2. Tüm araçlar QGC haritasında görünüp GPS/EKF kilidi aldıktan sonra koordinatör başlatılır:
```bash
# Varsayılan config/mission.json ile çalıştır
./mission_app

# Veya özel bir görev yapılandırmasıyla çalıştır
./mission_app config/mission.json
```
> **Yeni Araç Ekleme:** Yeni bir İHA veya İKA eklemek için C koduna dokunmadan yalnızca json dosyası içindeki `vehicles` dizisine yeni araç kaydını eklemek ve ilgili araç sayısını başlatmak yeterlidir.

---

## 4. Uygulanan Algoritmalar ve Sistem Akışı

### 4.1 Alan Tarama ve Otomatik Alan Bölme: Boustrophedon (`planner.c`)
* Görev sahası, sistemdeki aktif `CAP_AERIAL_SCAN` yetenekli İHA sayısına ($N$) göre `boustrophedon_partition()` ile otomatik olarak $N$ eşit dikey alt-bölgeye bölünür.
* Her alt-bölge için yerel metre ofsetleri WGS84 enlem/boylam değerlerine dönüştürülerek zigzag (*Boustrophedon*) ara noktaları üretilir ve kuyruğa ayrı bir `TASK_AERIAL_SCAN` görevi olarak eklenir.
* **İrtifa Katmanlama (*Vertical Deconfliction*):** Çoklu İHA operasyonunda çarpışma riskini ortadan kaldırmak için her İHA'ya $h_k = h_{\text{base}} + 5k\text{ m}$ olacak şekilde farklı seyir irtifası (`15 m`, `20 m`, ...) atanır.

### 4.2 Çok Araçlı Görev Atama: Macar Algoritması & Yetenek Kuyruğu
* Araçlar isimle değil, **yetenek bitmask'leri** (`CAP_AERIAL_SCAN`, `CAP_GROUND_REACH`) ile eşleştirilir.
* Her yetenek grubu için boşta ve bağlı araçlar ($n_{\text{row}}$) ile bekleyen görevler ($n_{\text{col}}$) arasında Haversine mesafesi ve batarya cezasını (`mesafe + 0.5 × (100 - batarya%)`) içeren bir maliyet matrisi oluşturulur.
* **Macar Algoritması (*Hungarian / Kuhn-Munkres*, $O(n^3)$):** En kısa artırıcı yol (*shortest augmenting path*) formunda uygulanmıştır; araç sayısı ile görev sayısının eşit olmadığı (*unbalanced*) durumlarda sıfır dolgusu (*dummy padding*) ile global minimum toplam maliyetli optimal eşleştirmeyi üretir.
* **Seçim Gerekçesi:** Açgözlü (*greedy*) en yakın komşu yaklaşımının aksine tüm araç–görev çiftlerini birlikte optimize ederek toplam enerji/mesafe maliyetini minimize eder ve küçük/orta ölçekli sürülerde mikrosaniyeler içinde deterministik optimal çözüm verir.

### 4.3 Güvenli Haberleşme ve 4 Aşamalı Durum Makinesi 
* **Haberleşme Güvenilirliği:** `GPS_RAW_INT` üzerinden 3D Fix doğrulaması; `mavlink_parse_char_buffer` ile kanal çakışmasız çözümleme; `COMMAND_ACK` doğrulaması + `2000 ms` zaman aşımı + 3 yeniden deneme; 1 Hz GCS `HEARTBEAT` gönderimi; yalnızca hedef değiştiğinde yönlendirme komutu gönderimi.
* **Hata Toleransı ve Kayıt:** `5000 ms` `HEARTBEAT` zaman aşımı veya `≤ %20` kritik batarya durumunda araç `FAULT` olarak işaretlenir, `RTL` gönderilir ve aktif görevi kaldığı `current_wp` noktasından başka araca devredilir. Görev süresince telemetri (1 Hz) ve olay kayıtları `simulation/logs/` altına CSV olarak yazılır.
* **Durum Makinesi:**
  1. **`STATE_INIT`**: Tüm araçlarda 3D GPS kilidi beklenir; İHA sayısına göre tarama alt-bölgeleri ve (istenirse) rastgele hedefler üretilip `TaskQueue`'ya eklenir.
  2. **`STATE_PREPARE`**: Tüm araçlar bloklamasız (*non-blocking*) `prepare()` ile paralel hazırlanır (`UAV`: `GUIDED → ARM → TAKEOFF`; `UGV`: `GUIDED → ARM`, `TAKEOFF` gönderilmez).
  3. **`STATE_RUNNING`**: Macar algoritması ile görevler dağıtılır; İHA'lar alan taraması yaparken keşfettikleri hedefleri `TASK_GROUND_REACH` olarak kuyruğa ekler ve İKA'lar hedeflere yönlendirilir. Görev, **tüm tarama noktaları ve keşfedilen tüm kara hedefleri tamamlanmadan** sonlanmaz.
  4. **`STATE_MISSION_COMPLETE`**: Tüm hava araçlarına `LAND`, kara araçlarına `HOLD` komutu gönderilir ve soketler kapatılmadan önce 2 sn güvenli kapanış beklenir.

### 4.4 Hedef Tespiti Modeli ve Bilinen Sınırlamalar
Hedef koordinatları `config/mission.json` dosyasından okunur veya görev sahası içinde rastgele üretilir. Mevcut simülasyonda gerçek bir kamera/görüntü işleme hattı yerine Haversine mesafesi tabanlı **sanal sensör modeli** ($d(\text{İHA}, \text{Hedef}) \le R_{\text{detect}}$) kullanılmaktadır. Görüş hattı engelleri ve kamera açısı modellenmemiştir; ancak tespit olayı koordinatöre yalnızca `(lat, lon)` olarak iletildiği için ileride gerçek bir algılama düğümüyle aynı arayüz üzerinden değiştirilebilir.

---

## 5. Simülasyon Test Kaydı ve Görseller

* **Faz 1 (1 İHA + 1 İKA) Test Kaydı:** [YouTube — İHA–İKA Heterojen Sürü Koordinasyonu](https://www.youtube.com/watch?v=6VOp2Cag1vo)
* **Çok Araçlı (2 İHA + 2 İKA) Final Test Kaydı:** *(YouTube bağlantısı eklenecek)*

| İHA-1 (Batı Bölgesi — 15 m) | İHA-2 (Doğu Bölgesi — 20 m) |
| :---: | :---: |
| ![İHA-1 Tarama](docs/screenshots/qgc_uav1_west_zone.jpg) | ![İHA-2 Tarama](docs/screenshots/qgc_uav2_east_zone.jpg) |
| **İKA-3 (Hedef #0)** | **İKA-4 (Hedef #2 → #1)** |
| ![İKA-3 Görev](docs/screenshots/qgc_ugv3_target.jpg) | ![İKA-4 Görev](docs/screenshots/qgc_ugv4_dual_target.jpg) |

---

## 6. Referanslar ve Literatür Taraması

1. **Kuhn, H. W. (1955).** *The Hungarian Method for the Assignment Problem*. Naval Research Logistics Quarterly, 2(1–2), 83–97.
2. **Choset, H. (2001).** *Coverage for Robotics — A Survey of Recent Results*. Annals of Mathematics and Artificial Intelligence, 31(1), 113–126.
3. **Gerkey, B. P., & Matarić, M. J. (2004).** *A Formal Analysis and Taxonomy of Task Allocation in Multi-Robot Systems*. The International Journal of Robotics Research (IJRR), 23(9), 939–954.
4. **Li, T., Li, Y., & Qian, Y. (2016).** *Improved Hungarian algorithm for assignment problems of serial-parallel systems*. Journal of Systems Engineering and Electronics, 27(4), 858–870. (DOI: `10.21629/JSEE.2016.04.14`)
5. **ArduPilot Documentation** — SITL, ArduCopter & ArduRover: https://ardupilot.org/
6. **MAVLink v2 Protocol & Official C Library (`c_library_v2`)**: https://mavlink.io/ | https://github.com/mavlink/c_library_v2
7. **UAV–UGV Heterojen Sürü Koordinasyonu Literatür Referansı**: https://arxiv.org/html/2412.12776v2
 
