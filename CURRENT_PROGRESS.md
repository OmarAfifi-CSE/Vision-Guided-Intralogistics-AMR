# 📌 Current Project Progress & Remaining Launch Checklist

> **Project:** `Vision-Guided-Intralogistics-AMR` (`CSE435 — Robotics` | Dr. Elshaimaa Nabil Nada)  
> **Overall Readiness:** **Software, Firmware & Docs = 100% Ready** · **Physical Hardware Assembly & Field Test = Remaining**

هذا الملف يوضح لأعضاء الفريق فورًا **إيه اللي خلص وجاهز 100%** وإيه **الخطوات العملية الدقيقة المتبقية فقط** عشان نركّب الهاردوير ونشغّل الروبوت كاملًا يوم المناقشة بدون أي لخبطة.

---

## ✅ 1. ما تم إنجازه واختباره بالكامل (100% Done)

| المسار / النظام | الحالة | تفاصيل الجاهزية |
| :--- | :---: | :--- |
| **ESP32 Subsumption Firmware** ([`slave_amr_controller.ino`](firmware/slave_amr_controller/slave_amr_controller.ino)) | ✅ جاهز 100% | معمارية **Brooks' Subsumption (Layers 0–3)**، شبكة Soft-AP مستقلّة (`Vision-AMR-Rover` / `12345678`)، بروتوكول `UDP 8888`، حماية `Watchdog` و `Deadman 400ms`، وفلتر `EMA` للسونار. |
| **Python Vision & WMS Backend** ([`software/backend/`](software/backend/)) | ✅ جاهز 100% | تتبع `ArUco ID 42` للروبوت و `Anchor ID 0` لتثبيت المحطات عند اهتزاز الكاميرا، توجيه زاوي بـ `Hysteresis`، جولة مستودع متعددة المحطات (`Warehouse Tour`)، واجتياز **11/11 اختبارًا آليًا** ([`test_vision_amr.py`](software/tests/test_vision_amr.py)). |
| **SCADA Operations Console** ([`software/frontend/`](software/frontend/)) | ✅ جاهز 100% | واجهة تشغيل صناعية تفتح كنافذة ديسكتوب مستقلة، سحب وإفلات للمحطات، قيادة يدوية (`W A S D / E / Space`)، وقراءات حية (`Sonar`, `Rover FSM`, `Rover pose`, `Heading yaw`, `Free SRAM`). |
| **الأدلة المرقّمة ومخطط التوصيل** ([`docs/00_START_HERE_ar.md`](docs/00_START_HERE_ar.md)) | ✅ جاهز 100% | 7 أدلة مرتبة (`00` → `06`) + مخطط توصيل دقيق لـ `ESP32 38-Pin CP2102` ([`wiring_diagram.png`](docs/assets/wiring_diagram.png)) + صور كل القطع الفعلية في [`docs/components/`](docs/components/). |
| **أكواد ArUco الجاهزة للطباعة** ([`aruco_markers_printable_sheet.png`](software/assets/aruco_markers_printable_sheet.png)) | ✅ جاهز 100% | ورقة A4 جاهزة للطباعة والقص بخط واحد في المنتصف (`ID 42` للروبوت + `ID 0` للأرضية). |

---

## ⏳ 2. الخطوات المتبقية فقط لتشغيل الروبوت بالكامل (5 مراحل عملية)

> 💡 **ملاحظة سريعة للفريق:** الكود والواجهة جاهزين تمامًا ومش محتاجين أي تعديل برمجي! كل اللي ناقص هو تجميع القطع الـ 9 وتوصيل **8 أسلاك إشارة فقط (بدون أي مقاومات)** ثم تشغيل الاختبار.

### المرحلة 1: استلام ومراجعة القطع + شحن البطاريات (~15 دقيقة)
- [ ] مراجعة كل القطع الـ 9 + المستلزمات الصغيرة (`Breadboard 400-Pin` + `Jumpers M-F/F-F/M-M` + مكثف `470 µF 16V` + كابل `Micro-USB Data`) مقابل الجدول والصور في **[`docs/02_hardware_bom_and_wiring_ar.md`](docs/02_hardware_bom_and_wiring_ar.md)**.
- [ ] فحص أطراف الموتورين الصفر في شاسيه الـ `2-Layer Wood`: لو بدون أسلاك، الحِم سلكين في كل موتور (أو في أي محل صيانة بـ 10 ج.م).
- [ ] شحن بطاريتي **`EVE 18650 (2550mAh)`** بالكامل في شاحن **`GENPRO G86U2`** حتى تضيء اللمبة الخضراء.
- [ ] طباعة [`software/assets/aruco_markers_printable_sheet.png`](software/assets/aruco_markers_printable_sheet.png) على ورق A4 مطفي وقصّها من المنتصف مع ترك الإطار الأبيض حول المربع الأسود.

### المرحلة 2: التجميع الميكانيكي على الشاسيه الخشب الدورين (~25 دقيقة)
- [ ] **الدور السفلي (`Lower Deck`):** تركيب الموتورين الصفر + العجلتين `65mm` + عجلة الكاستر الحرة (`Free Wheel`)، وتثبيت حامل البطاريات + `L298N` + `ESP32 38-Pin` + `Mini Breadboard`، وتثبيت سيرفو الرادار **`SG90 #1`** في المقدمة الأمامية.
- [ ] **الدور العلوي (`Upper Wood Deck`):** ربط الأعمدة المعدنية وتثبيت اللوح العلوي، ولصق علامة **`ArUco ID 42`** مفرودة تمامًا في المنتصف (مع اتجاه السهم للأمام)، وتثبيت سيرفو تفريغ الشحنة **`SG90 #2`** بجانب/خلف العلامة.

### المرحلة 3: التوصيل الكهربائي — 8 أسلاك إشارة فقط (~20 دقيقة)
اتبع المخطط المرئي **[`docs/assets/wiring_diagram.png`](docs/assets/wiring_diagram.png)** وقائمة التحقق في **[`docs/02_hardware_bom_and_wiring_ar.md`](docs/02_hardware_bom_and_wiring_ar.md)**:
- [ ] **ترك الـ 3 جمبرات راكبة على `L298N`** (`5V_EN`, `ENA`, `ENB`).
- [ ] **توصيل الطاقة:** بطارية `7.4V+` $\rightarrow$ `L298N 12V`، مخرج `L298N 5V` $\rightarrow$ خط `5V Rail` (+ مكثف **`470 µF 16V`** بين `5V` و `GND`) $\rightarrow$ `ESP32 5V/VIN` وأحمر السيرفوين.
- [ ] **توصيل حساس `HC-SR04 (3.3V–5V)` بدون مقاومات:** `VCC` $\rightarrow$ رجل **`ESP32 3V3`** (أول رجل شمال فوق)، `TRIG` $\rightarrow$ **`IO25`**، `ECHO` $\rightarrow$ **`IO35`** مباشرةً.
- [ ] **توصيل المواتير والسيرفو:** `L298N IN1–IN4` $\rightarrow$ **`IO26, IO27, IO32, IO33`**، سيرفو الرادار $\rightarrow$ **`IO13`**، سيرفو التفريغ $\rightarrow$ **`IO14`**.
- [ ] **توحيد الأرضي (`Common GND`):** ربط سالب البطارية + `L298N GND` + `ESP32 GND` + `HC-SR04 GND` + بني السيرفوين على خط واحد.

### المرحلة 4: رفع الفيرموير + اختبار المكتب الآمن (~20 دقيقة)
اتبع الخطوات التفصيلية في **[`docs/03_firmware_and_pc_setup_ar.md`](docs/03_firmware_and_pc_setup_ar.md)**:
- [ ] **⚠️ افصل البطاريات أولًا** ثم وصّل كابل `Micro-USB Data` وارفع [`slave_amr_controller.ino`](firmware/slave_amr_controller/slave_amr_controller.ino) بـ Arduino IDE (`ESP32 Dev Module` + مكتبة `ESP32Servo`).
- [ ] افصل الـ USB، شغّل البطارية، ثبّت حامل السونار الأسود (`HC-SR04 Holder`) على `SG90 #1` عند زاوية `90°` وذراع التفريغ على `SG90 #2` عند زاوية `0°`.
- [ ] ثبّت مكتبات البايثون على اللابتوب (`pip install -r software/requirements.txt`) وتأكد من نجاح الاختبارات (`python -m unittest discover -s software/tests -v`).
- [ ] **ارفع الروبوت عن الأرض**، اتصل بواي فاي **`Vision-AMR-Rover`** (`12345678`)، شغّل `python software/main.py`، وتأكد من `W/S/A/D/E` (اقلب سلكي أي موتور معكوس) وتأكد من توقف العجل فورًا عند تقريب يدك `< 15 سم` من السونار (**Layer 0**).

### المرحلة 5: تشغيل الكاميرا العلوية والقيادة الذاتية الكاملة (~15 دقيقة)
اتبع الدليل في **[`docs/04_camera_network_and_scada_ar.md`](docs/04_camera_network_and_scada_ar.md)**:
- [ ] الصق علامة **`ArUco ID 0`** في ركن الأرضية/الطاولة وثبّت موبايل **`DroidCam`** فوق الحلبة بالوضع العرضي (`Landscape`).
- [ ] وصّل **الموبايل واللابتوب** معًا بنفس شبكة الروبوت **`Vision-AMR-Rover`** (بدون راوتر ولا إنترنت!) وشغّل:
  ```powershell
  python software/main.py http://192.168.4.2:4747/video
  ```
- [ ] اختبر التوجيه الذاتي لمحطات `1–4` + السحب والإفلات للمحطات + جولة المستودع الكاملة (**`T`**) + تفريغ الشحنة + تفادي العوائق الأمامية.

---

## 👥 3. اقتراح توزيع الشغل على الفريق (تخلصوا كله في جلسة واحدة!)

| الدور | المسؤولية المحددة | الدليل المرجعي |
| :--- | :--- | :--- |
| **عضو 1 (الميكانيكا والتجميع)** | لحام أسلاك المواتير + تجميع الشاسيه الدورين + تثبيت السيرفو وحامل السونار + طباعة ولصق `ArUco 42 & 0`. | [`02_hardware_bom_and_wiring_ar.md`](docs/02_hardware_bom_and_wiring_ar.md) |
| **عضو 2 (الكهرباء والتوصيل)** | تجميع البريد بورد (`5V` + `GND` + مكثف `470 µF`) وتوصيل الـ 8 أسلاك ومراجعة المخطط سلك بسلك. | [`wiring_diagram.png`](docs/assets/wiring_diagram.png) |
| **عضو 3 (الفيرموير واللابتوب)** | رفع كود الـ `ESP32` + تثبيت البايثون + تنفيذ اختبار المكتب (`W/A/S/D/E` و `Layer 0`). | [`03_firmware_and_pc_setup_ar.md`](docs/03_firmware_and_pc_setup_ar.md) |
| **عضو 4 (الرؤية والعرض)** | تجهيز ترايبود الموبايل + `DroidCam` + معايرة المحطات على الحلبة + مراجعة أسئلة المنهج (`05` و `06`). | [`04_camera_network_and_scada_ar.md`](docs/04_camera_network_and_scada_ar.md) |
