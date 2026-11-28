# Model PMSM dla sterowania CCS-MPC oraz jego odmiany

**CCS-MPC (Continuous Control Set Model Predictive Control)** w napędach z silnikami PMSM traktuje napięcia zadane $u_d, u_q$ jako zmienne ciągłe wyznaczane na drodze optymalizacji kwadratowej funkcji kosztu, a na wyjściu wykorzystuje klasyczny modulator **SVPWM**. W przeciwieństwie do odmiany ze skończonym zbiorem sterowań (FCS-MPC), gwarantuje to stałą częstotliwość przełączania tranzystorów falownika oraz znacznie mniejsze tętnienia prądu i momentu w stanie ustalonym.

---

## 1. Wyprowadzenie modelu PMSM dla CCS-MPC

### Krok 1: Ciągły model w układzie wirującym $(d, q)$
Przyjmując klasyczne założenia upraszczające (symetria uzwojeń, brak nasycenia i strat w rdzeniu), równania napięciowe stojana w układzie współrzędnych wirujących z prędkością elektryczną $\omega_e = p \omega_m$ mają postać:

$$u_d(t) = R_s i_d(t) + L_d \frac{di_d(t)}{dt} - \omega_e(t) L_q i_q(t)$$

$$u_q(t) = R_s i_q(t) + L_q \frac{di_q(t)}{dt} + \omega_e(t) L_d i_d(t) + \omega_e(t) \psi_f$$

Przekształcając powyższy układ do postaci równań stanu dla pochodnych prądów:

$$\frac{di_d(t)}{dt} = -\frac{R_s}{L_d} i_d(t) + \frac{L_q}{L_d} \omega_e(t) i_q(t) + \frac{1}{L_d} u_d(t)$$

$$\frac{di_q(t)}{dt} = -\frac{L_d}{L_q} \omega_e(t) i_d(t) - \frac{R_s}{L_q} i_q(t) + \frac{1}{L_q} u_q(t) - \frac{\psi_f}{L_q} \omega_e(t)$$

W zapisie macierzowym ciągły model stanu przyjmuje postać:

$$\dot{\mathbf{x}}(t) = \mathbf{A}_c(\omega_e)\mathbf{x}(t) + \mathbf{B}_c\mathbf{u}(t) + \mathbf{d}_c(\omega_e)$$

gdzie:
* **Wektor stanu i sterowania:** $\mathbf{x}(t) = \begin{bmatrix} i_d(t) & i_q(t) \end{bmatrix}^T, \quad \mathbf{u}(t) = \begin{bmatrix} u_d(t) & u_q(t) \end{bmatrix}^T$
* **Macierz systemu (zależna od prędkości – układ LTV):**

$$\mathbf{A}_c(\omega_e) = \begin{bmatrix} -\frac{R_s}{L_d} & \omega_e \frac{L_q}{L_d} \\ -\omega_e \frac{L_d}{L_q} & -\frac{R_s}{L_q} \end{bmatrix}$$

* **Macierz wejścia oraz wektor zakłócenia mierzalnego (siła elektromotoryczna rotacji BEMF):**

$$\mathbf{B}_c = \begin{bmatrix} \frac{1}{L_d} & 0 \\ 0 & \frac{1}{L_q} \end{bmatrix}, \quad \mathbf{d}_c(\omega_e) = \begin{bmatrix} 0 \\ -\frac{\psi_f}{L_q}\omega_e \end{bmatrix}$$

*(Dla maszyny z magnesami powierzchniowymi SPMSM zachodzi $L_d = L_q = L_s$, natomiast dla maszyny z magnesami zagłębionymi IPMSM $L_d \neq L_q$).*

---

### Krok 2: Dyskretyzacja modelu (okres próbkowania $T_s$)
Ponieważ mechaniczna stała czasowa napędu jest o rzędy wielkości większa od stałej elektrycznej ($T_m \gg T_e$), w horyzoncie predykcji pętli prądowej zakłada się lokalną stałość prędkości kątowej: $\omega_e(k+1) \approx \omega_e(k)$.

Stosując dyskretyzację metodą Eulera w przód ($\dot{\mathbf{x}}(t) \approx \frac{\mathbf{x}(k+1) - \mathbf{x}(k)}{T_s}$), otrzymujemy równanie różnicowe:

$$\mathbf{x}(k+1) = \mathbf{A}(k)\mathbf{x}(k) + \mathbf{B}\mathbf{u}(k) + \mathbf{d}(k)$$

gdzie macierze dyskretne wynoszą:

$$\mathbf{A}(k) = \mathbf{I}_2 + T_s \mathbf{A}_c(\omega_e(k)) = \begin{bmatrix} 1 - \frac{T_s R_s}{L_d} & T_s \omega_e(k) \frac{L_q}{L_d} \\ -T_s \omega_e(k) \frac{L_d}{L_q} & 1 - \frac{T_s R_s}{L_q} \end{bmatrix}$$

$$\mathbf{B} = T_s \mathbf{B}_c = \begin{bmatrix} \frac{T_s}{L_d} & 0 \\ 0 & \frac{T_s}{L_q} \end{bmatrix}, \quad \mathbf{d}(k) = T_s \mathbf{d}_c(\omega_e(k)) = \begin{bmatrix} 0 \\ -\frac{T_s \psi_f}{L_q}\omega_e(k) \end{bmatrix}$$

> **Uwaga implementacyjna:** Przy wysokich prędkościach obrotowych i niskim stosunku częstotliwości próbkowania do częstotliwości podstawowej ($f_s / f_e$), aproksymacja Eulera przesuwa bieguny sprzężone na zewnątrz okręgu jednostkowego. W napędach wysokoobrotowych stosuje się dokładną dyskretyzację ZOH ($\mathbf{A}_d = e^{\mathbf{A}_c T_s}$) rozwiniętą w szereg Taylora do drugiego wyrazu lub metodę biliniową Tustina.

---

### Krok 3: Sformułowanie przyrostowe (eliminacja uchybu ustalonego)
Model pozycyjny z Kroku 2 jest wrażliwy na niedopasowanie parametrów ($R_s, L_d, L_q, \psi_f$) oraz nieliniowości falownika (czas martwy, spadki napięć na kluczach), co powoduje powstanie uchybu ustalonego. Aby wprowadzić naturalne działanie całkujące bez dokładania zewnętrznych integratorów, stosuje się **postać przyrostową (Velocity / Incremental Form)**.

Definiując przyrosty $\Delta \mathbf{x}(k) = \mathbf{x}(k) - \mathbf{x}(k-1)$ oraz $\Delta \mathbf{u}(k) = \mathbf{u}(k) - \mathbf{u}(k-1)$ i przyjmując $\Delta \mathbf{d}(k) = \mathbf{d}(k) - \mathbf{d}(k-1) \approx \mathbf{0}$ (stała prędkość między dwoma sąsiednimi taktami PWM), odejmujemy równania stanu z chwil $k$ oraz $k-1$:

$$\Delta \mathbf{x}(k+1) = \mathbf{A}(k)\Delta \mathbf{x}(k) + \mathbf{B}\Delta \mathbf{u}(k)$$

Zapisując stan w chwili $k+1$ bezpośrednio:

$$\mathbf{x}(k+1) = \mathbf{x}(k) + \mathbf{A}(k)\Delta \mathbf{x}(k) + \mathbf{B}\Delta \mathbf{u}(k)$$

Z równania predykcji całkowicie wypada wówczas człon $\mathbf{d}(k)$ ze strumieniem $\psi_f$, a optymalizator wylicza przyrost napięcia $\Delta \mathbf{u}(k)$, który jest następnie sumowany w akumulatorze: $\mathbf{u}(k) = \mathbf{u}(k-1) + \Delta \mathbf{u}(k)$.

---

### Krok 4: Równania predykcji wielokrokowej ($N_p, N_c$)
Niech $N_p$ oznacza horyzont predykcji, a $N_c$ horyzont sterowania ($N_c \le N_p$). Iterując dyskretny model pozycyjny na $N_p$ kroków w przód przy zamrożonej macierzy $\mathbf{A} = \mathbf{A}(k)$:

$$\mathbf{x}(k+1|k) = \mathbf{A}\mathbf{x}(k) + \mathbf{B}\mathbf{u}(k|k) + \mathbf{d}(k)$$

$$\mathbf{x}(k+2|k) = \mathbf{A}^2\mathbf{x}(k) + \mathbf{A}\mathbf{B}\mathbf{u}(k|k) + \mathbf{B}\mathbf{u}(k+1|k) + (\mathbf{A}+\mathbf{I})\mathbf{d}(k)$$

Składając predykcje w jeden zapis macierzowy:

$$\mathbf{X} = \mathbf{\Phi}\mathbf{x}(k) + \mathbf{\Gamma}\mathbf{U} + \mathbf{\Psi}\mathbf{D}$$

gdzie:
* $\mathbf{X} = \begin{bmatrix} \mathbf{x}(k+1|k)^T & \mathbf{x}(k+2|k)^T & \dots & \mathbf{x}(k+N_p|k)^T \end{bmatrix}^T \in \mathbb{R}^{2N_p \times 1}$
* $\mathbf{U} = \begin{bmatrix} \mathbf{u}(k|k)^T & \mathbf{u}(k+1|k)^T & \dots & \mathbf{u}(k+N_c-1|k)^T \end{bmatrix}^T \in \mathbb{R}^{2N_c \times 1}$
* $\mathbf{D} = \begin{bmatrix} \mathbf{d}(k)^T & \mathbf{d}(k)^T & \dots & \mathbf{d}(k)^T \end{bmatrix}^T \in \mathbb{R}^{2N_p \times 1}$

Macierze predykcji mają strukturę blokową:

$$\mathbf{\Phi} = \begin{bmatrix} \mathbf{A} \\ \mathbf{A}^2 \\ \vdots \\ \mathbf{A}^{N_p} \end{bmatrix}, \quad \mathbf{\Gamma} = \begin{bmatrix} \mathbf{B} & \mathbf{0} & \dots & \mathbf{0} \\ \mathbf{A}\mathbf{B} & \mathbf{B} & \dots & \mathbf{0} \\ \vdots & \vdots & \ddots & \vdots \\ \mathbf{A}^{N_p-1}\mathbf{B} & \mathbf{A}^{N_p-2}\mathbf{B} & \dots & \sum_{i=0}^{N_p-N_c}\mathbf{A}^i\mathbf{B} \end{bmatrix}, \quad \mathbf{\Psi} = \begin{bmatrix} \mathbf{I} & \mathbf{0} & \dots & \mathbf{0} \\ \mathbf{A} & \mathbf{I} & \dots & \mathbf{0} \\ \vdots & \vdots & \ddots & \vdots \\ \mathbf{A}^{N_p-1} & \mathbf{A}^{N_p-2} & \dots & \mathbf{I} \end{bmatrix}$$

*(W wersji przyrostowej wektor $\mathbf{U}$ zastępujemy wektorem przyrostów $\Delta\mathbf{U}$, a odpowiedź swobodna bazuje na $\mathbf{x}(k)$ i $\Delta\mathbf{x}(k)$ bez członu $\mathbf{\Psi}\mathbf{D}$).*

---

### Krok 5: Funkcja kosztu i optymalizacja (Analityczna vs. QP)
Definiujemy kwadratową funkcję kosztu $J$ ważącą uchyb śledzenia trajektorii zadanej $\mathbf{X}_{ref}$ oraz wydatek energetyczny / przyrosty sterowania:

$$J = (\mathbf{X}_{ref} - \mathbf{X})^T \mathbf{Q} (\mathbf{X}_{ref} - \mathbf{X}) + (\mathbf{U} - \mathbf{U}_{ref})^T \mathbf{R} (\mathbf{U} - \mathbf{U}_{ref})$$

*(W modelu przyrostowym drugi człon ma postać $\Delta\mathbf{U}^T \mathbf{R} \Delta\mathbf{U}$, co gwarantuje brak sprzeczności między zerowym uchybem prądu a niezerowym napięciem w stanie ustalonym; w modelu pozycyjnym $\mathbf{U}_{ref}$ to napięcie stanu ustalonego wyliczone z modelu lub poprzedniego kroku).*

Oznaczając odpowiedź swobodną układu jako $\mathbf{X}_{free} = \mathbf{\Phi}\mathbf{x}(k) + \mathbf{\Psi}\mathbf{D}$ oraz uchyb odpowiedzi swobodnej jako $\mathbf{E} = \mathbf{X}_{ref} - \mathbf{X}_{free}$, po podstawieniu $\mathbf{X} = \mathbf{X}_{free} + \mathbf{\Gamma}\mathbf{U}$ (dla $\mathbf{U}_{ref} = \mathbf{0}$ lub dla postaci przyrostowej $\Delta\mathbf{U}$) otrzymujemy standardową formę kwadratową:

$$J(\mathbf{U}) = \frac{1}{2}\mathbf{U}^T \mathbf{H} \mathbf{U} + \mathbf{f}^T \mathbf{U} + \text{const}$$

gdzie hesjan $\mathbf{H}$ i wektor gradientu $\mathbf{f}$ wynoszą:

$$\mathbf{H} = 2(\mathbf{\Gamma}^T \mathbf{Q} \mathbf{\Gamma} + \mathbf{R}), \quad \mathbf{f} = -2\mathbf{\Gamma}^T \mathbf{Q} \mathbf{E}$$

W zależności od podejścia do ograniczeń otrzymujemy dwa rozwiązania:

1. **Rozwiązanie bez ograniczeń (Unconstrained CCS-MPC):**
   Przyrównując gradient $\nabla_{\mathbf{U}} J = \mathbf{0}$, dostajemy zamkniętą formułę analityczną:

   $$\mathbf{U}^* = -\mathbf{H}^{-1}\mathbf{f} = (\mathbf{\Gamma}^T \mathbf{Q} \mathbf{\Gamma} + \mathbf{R})^{-1} \mathbf{\Gamma}^T \mathbf{Q} \mathbf{E}$$

   Zgodnie z zasadą horyzontu przesuwnego (Receding Horizon) pobieramy tylko pierwszy wektor $\mathbf{u}^*(k) = \begin{bmatrix} \mathbf{I}_2 & \mathbf{0} & \dots & \mathbf{0} \end{bmatrix} \mathbf{U}^*$, po czym rzutujemy go na ograniczenie koła wpisanego w sześciokąt falownika ($u_d^2 + u_q^2 \le U_{max}^2$, gdzie $U_{max} = \frac{U_{dc}}{\sqrt{3}}$).

2. **Rozwiązanie z ograniczeniami (Constrained QP CCS-MPC):**
   Uwzględniamy fizyczne ograniczenia napięciowe i prądowe bezpośrednio w zadaniu optymalizacji:

   $$u_d^2(k+i) + u_q^2(k+i) \le U_{max}^2, \quad i_d^2(k+i) + i_q^2(k+i) \le I_{max}^2$$

   Aby uniknąć rozwiązywania nieliniowego zadania QCQP w przerwaniu PWM, okrąg napięć i prądów aproksymuje się wpisanym wielokątem foremnym (np. sześciokątem lub ośmiokątem), co sprowadza ograniczenia do układu nierówności liniowych $\mathbf{M}\mathbf{U} \le \mathbf{\gamma}$. Problem redukuje się do **programowania kwadratowego (QP)**:

   $$\min_{\mathbf{U}} \frac{1}{2}\mathbf{U}^T \mathbf{H} \mathbf{U} + \mathbf{f}^T \mathbf{U} \quad \text{przy ograniczeniach} \quad \mathbf{M}\mathbf{U} \le \mathbf{\gamma}$$

---

### Krok 6: Kompensacja opóźnienia o jeden krok (One-Step Delay Compensation)
W implementacji na mikrokontrolerze napięcie $\mathbf{u}^*(k)$ wyliczone na podstawie pomiarów z chwili $k$ zostaje fizycznie wystawione przez modulator PWM dopiero w takcie $k+1$. Brak uwzględnienia tego faktu wprowadza opóźnienie fazowe i oscylacje.
Kompensacja polega na dwuetapowym rachunku:
1. Wyznaczenie estymaty stanu $\hat{\mathbf{x}}(k+1|k) = \mathbf{A}(k)\mathbf{x}(k) + \mathbf{B}\mathbf{u}(k) + \mathbf{d}(k)$ przy użyciu aktualnie realizowanego w falowniku napięcia $\mathbf{u}(k)$.
2. Podstawienie $\hat{\mathbf{x}}(k+1|k)$ jako stanu początkowego do równań z Kroku 4 i wyznaczenie sekwencji sterowań począwszy od chwili $k+1$.

---

## 2. Wersje i klasyfikacja algorytmów CCS-MPC dla PMSM

Algorytmy CCS-MPC w napędach elektrycznych dzieli się według czterech głównych kryteriów projektowych:

### A. Podział ze względu na metodę optymalizacji i obsługę ograniczeń
* **Unconstrained (Analytical) CCS-MPC:** Wykorzystuje jawne rozwiązanie algebraiczne $\mathbf{U}^* = -\mathbf{H}^{-1}\mathbf{f}$ z klasycznym blokiem anty-windup / nasyceniem wektora napięcia przed SVPWM. Wymaga minimalnej mocy obliczeniowej (kilkadziesiąt operacji MAC), dzięki czemu bez problemu działa z częstotliwością $20\text{--}50\text{ kHz}$ na standardowych rdzeniach Cortex-M4/M7.
* **Deadbeat Predictive Current Control (DB-PCC):** Szczególny przypadek brzegowy analitycznego CCS-MPC, w którym przyjmuje się $N_p = 1$, $N_c = 1$ oraz zerową wagę sterowania $\mathbf{R} = \mathbf{0}$. Prawo sterowania upraszcza się do odwrócenia modelu w jednym kroku:

  $$\mathbf{u}^*(k) = \mathbf{B}^{-1}\left(\mathbf{x}_{ref}(k+1) - \mathbf{A}(k)\mathbf{x}(k) - \mathbf{d}(k)\right)$$

  Zapewnia najwyższe możliwe pasmo przenoszenia, ale silnie wzmacnia szum pomiarowy ADC i jest bardzo wrażliwy na błędne oszacowanie indukcyjności $L_d, L_q$.
* **Explicit CCS-MPC (eMPC):** Zadanie QP z ograniczeniami jest rozwiązywane *offline* metodą programowania wieloparametrycznego (mp-QP). Przestrzeń stanu dzielona jest na wielościany (regiony krytyczne), a prawo sterowania ma postać odcinkowo-afinicznej funkcji $\mathbf{u}(k) = \mathbf{F}_r \mathbf{x}(k) + \mathbf{g}_r$. W czasie rzeczywistym mikrokontroler jedynie wyszukuje aktywny region w drzewie binarnym. Wadą jest eksplozja kombinatoryczna liczby regionów przy większym $N_p$ oraz trudność aktualizacji modelu przy zmianach prędkości $\omega_e$.
* **Implicit (Online QP) CCS-MPC:** Pełne zadanie QP z ograniczeniami poligonalnymi rozwiązywane *online* w każdym cyklu PWM za pomocą dedykowanych, szybkich solverów (np. metoda zbiorów aktywnych *Active-Set*, szybkie metody gradientowe *FISTA*, *ADMM* / *OSQP*, *HPIPM*). Pozwala dynamicznie aktualizować macierz $\mathbf{A}(\omega_e)$, zmieniać napięcie szyny $U_{dc}$ oraz płynnie wchodzić w obszar osłabiania strumienia (Field Weakening) na granicy sześciokąta napięć.

### B. Podział ze względu na strukturę pętli regulacji
* **Kaskadowy CCS-MPC (Cascaded CCS-MPCC):** Regulator CCS-MPC pracuje wyłącznie w wewnętrznej pętli prądowej (zastępując dwa regulatory PI oraz odsprzęganie), natomiast nadrzędna pętla prędkości opiera się na klasycznym regulatorze PI, IP, LQR lub Ślizgowym (SMC) wraz z blokiem wyznaczania trajektorii MTPA/MTPV.
* **Jednopętlowy / Bezpośredni CCS-MPC (Single-Loop Speed/Torque CCS-MPC):** Wektor stanu zostaje rozszerzony o równanie mechaniczne: $\mathbf{x} = \begin{bmatrix} i_d & i_q & \omega_m \end{bmatrix}^T$. Jeden regulator optymalizuje jednocześnie trajektorię prędkości i prądów, a ograniczenie prądu maksymalnego stojana ($I_{max}$) wynika wprost z ograniczeń nałożonych na zmienne stanu w problemie QP. Ze względu na dużą rozpiętość stałych czasowych ($T_m \gg T_e$) często stosuje się tu **Multi-rate MPC** lub technikę **Move Blocking** (zagęszczone kroki na początku horyzontu i rzadsze w dalszej części).

### C. Podział ze względu na metodę kompensacji zaburzeń i niepewności (Offset-Free CCS-MPC)
Ponieważ indukcyjności $L_d(i_d, i_q), L_q(i_d, i_q)$ zmieniają się wraz z nasyceniem magnetowodu, a rezystancja $R_s(T)$ i strumień $\psi_f(T)$ płyną z temperaturą, powstały trzy główne warianty uodpornione:
* **Incremental CCS-MPC:** Opisany w Kroku 3 wariant operujący na przyrostach $\Delta\mathbf{u}(k)$.
* **Disturbance-Observer-Based CCS-MPC (DOB / ESO CCS-MPC):** Model nominalny wspomagany jest przez równoległy obserwator zakłóceń (np. *Extended State Observer* znany z ADRC, obserwator Luenbergera lub filtr Kalmana), który w każdym kroku estymuje zagregowany wektor zaburzeń $\hat{\mathbf{f}}(k)$ reprezentujący niezmodelowaną dynamikę i odchyłki parametrów:

  $$\mathbf{x}(k+1) = \mathbf{A}_{nom}\mathbf{x}(k) + \mathbf{B}_{nom}\mathbf{u}(k) + \mathbf{d}_{nom}(k) + T_s \hat{\mathbf{f}}(k)$$

* **Model-Free / Ultra-Local CCS-MPC:** Całkowicie pomija parametry $R_s, \psi_f$ oraz sprzężenia skrośne, zastępując równania silnika modelem ultralokalnym $\frac{d\mathbf{i}}{dt} = \mathbf{F} + \mathbf{\alpha}\mathbf{u}$, w którym wektor $\mathbf{F}$ jest estymowany algebraicznie z bufora ostatnich pomiarów prądu i napięcia.

---

## 3. Porównanie wariantów w praktyce inżynierskiej

| Wariant CCS-MPC | Horyzont ($N_p$) | Obsługa ograniczeń ($U_{max}, I_{max}$) | Obciążenie CPU (np. STM32G4 / H7) | Odporność na rozrzut parametrów | Typowe zastosowanie |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **DB-PCC (Deadbeat)** | $N_p = 1$ | Zewnętrzna saturacja kołowa | Bardzo niskie ($\lt 2\ \mu\text{s}$) | Niska (wymaga obserwatora zakłóceń) | Szybkie pętle prądowe serwonapędów |
| **Unconstrained Incremental CCS-MPC** | $N_p \in \{2, \dots, 4\}$ | Zewnętrzna saturacja + anti-windup | Niskie ($3\text{--}8\ \mu\text{s}$) | Wysoka (wbudowane całkowanie) | Zamiennik FOC PI w napędach ogólnego przeznaczenia |
| **Explicit CCS-MPC (eMPC)** | $N_p \in \{2, \dots, 4\}$ | Dokładna (wielościany *offline*) | Średnie (zależne od głębokości drzewa) | Średnia (trudna adaptacja macierzy online) | Układy o stałych parametrach i sztywnych ograniczeniach |
| **Online QP CCS-MPC + ESO** | $N_p \in \{3, \dots, 10\}$ | Dokładna *online* (aproksymacja poligonalna) | Wysokie ($15\text{--}40\ \mu\text{s}$ lub akceleracja FPGA) | Bardzo wysoka (adaptacja $L_d, L_q$ + ESO) | Napędy trakcyjne EV (głębokie osłabianie strumienia i MTPV) |