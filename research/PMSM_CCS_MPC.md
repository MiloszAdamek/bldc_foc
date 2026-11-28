# Model PMSM dla sterowania CCS-MPC oraz jego odmiany

## 1. Założenia i oznaczenia

**CCS-MPC** (*Continuous Control Set Model Predictive Control*) optymalizuje ciągły wektor napięcia stojana. Wyznaczone napięcie jest następnie realizowane przez modulator PWM lub SVPWM.

Przy klasycznym PWM/SVPWM częstotliwość przełączania jest zwykle ustalana przez nośną modulatora. CCS-MPC umożliwia więc pracę ze stałą częstotliwością przełączania, ale nie gwarantuje samo z siebie mniejszych tętnień niż każda odmiana FCS-MPC. Tętnienia zależą również od częstotliwości przełączania, okresu próbkowania, modulatora i sposobu realizacji sterowania.

Przyjmujemy:

* $p$ — liczbę par biegunów,

* $\omega_e = p \omega_m$ — prędkość elektryczną,

* $R_s$ — rezystancję stojana,

* $L_d, L_q$ — indukcyjności w osiach $d, q$,

* $\psi_f$ — strumień magnesów trwałych,

* $T_s$ — okres próbkowania.

Równania są zapisane przy użyciu typowej konwencji transformacji Parka. Przy innej normalizacji tej transformacji współczynniki w równaniach i ograniczeniach napięciowych mogą być inne.

## 2. Model PMSM w układzie $dq$

### 2.1. Równania napięciowe

Równania napięciowe stojana w wirującym układzie współrzędnych $dq$ mają postać:

$$
\begin{aligned} u_d &= R_s i_d + \frac{d\psi_d}{dt} - \omega_e \psi_q, \\ u_q &= R_s i_q + \frac{d\psi_q}{dt} + \omega_e \psi_d. \end{aligned}
$$

Dla modelu ze stałymi indukcyjnościami:

$$
\psi_d = L_d i_d + \psi_f, \qquad \psi_q = L_q i_q.
$$

Po podstawieniu strumieni otrzymujemy równania dynamiki prądów:

$$
\boxed{ \begin{aligned} \frac{di_d}{dt} &= \frac{1}{L_d} \left(u_d - R_s i_d + \omega_e L_q i_q\right), \\ \frac{di_q}{dt} &= \frac{1}{L_q} \left(u_q - R_s i_q - \omega_e (L_d i_d + \psi_f)\right). \end{aligned} }
$$

### 2.2. Zapis przestrzeni stanów

Definiujemy wektor stanu i wektor sterowania:

$$
\mathbf{x} = \begin{bmatrix} i_d \\ i_q \end{bmatrix}, \qquad \mathbf{u} = \begin{bmatrix} u_d \\ u_q \end{bmatrix}.
$$

Model ciągły zapisujemy jako:

$$
\dot{\mathbf{x}} = \mathbf{A}_c(\omega_e)\mathbf{x} + \mathbf{B}_c\mathbf{u} + \mathbf{g}_c(\omega_e),
$$

gdzie:

$$
\mathbf{A}_c(\omega_e) = \begin{bmatrix} -\dfrac{R_s}{L_d} & \omega_e\dfrac{L_q}{L_d} \\ -\omega_e\dfrac{L_d}{L_q} & -\dfrac{R_s}{L_q} \end{bmatrix},
$$

$$
\mathbf{B}_c = \begin{bmatrix} \dfrac{1}{L_d} & 0 \\ 0 & \dfrac{1}{L_q} \end{bmatrix}, \qquad \mathbf{g}_c(\omega_e) = \begin{bmatrix} 0 \\ -\dfrac{\omega_e\psi_f}{L_q} \end{bmatrix}.
$$

Wektor $\mathbf{g}_c$ zawiera składnik związany z siłą elektromotoryczną wsteczną. Jest to składnik addytywny modelu — nie należy mylić go z macierzą bezpośredniego przejścia $\mathbf{D}$ w równaniu wyjścia.

Dla SPMSM często przyjmuje się $L_d \approx L_q$. Dla IPMSM zwykle $L_d \neq L_q$.

## 3. Równanie wyjścia $\mathbf{y} = \mathbf{C}\mathbf{x} + \mathbf{D}\mathbf{u}$

Pełny model przestrzeni stanów zawiera również równanie wyjścia:

$$
\mathbf{y}(t) = \mathbf{C}_c\mathbf{x}(t) + \mathbf{D}_c\mathbf{u}(t).
$$

Po dyskretyzacji, przy standardowym próbkowaniu wyjścia:

$$
\mathbf{y}_k = \mathbf{C}\mathbf{x}_k + \mathbf{D}\mathbf{u}_k.
$$

Macierz $\mathbf{C}$ określa, które zmienne stanu są wyjściem, a $\mathbf{D}$ opisuje bezpośredni wpływ wejścia na wyjście w tej samej chwili.

### 3.1. Wyjściem są prądy $dq$

W typowej pętli prądowej stanem i wyjściem są te same prądy:

$$
\mathbf{x} = \begin{bmatrix} i_d \\ i_q \end{bmatrix}, \qquad \mathbf{y} = \begin{bmatrix} i_d \\ i_q \end{bmatrix}.
$$

Wtedy:

$$
\boxed{ \mathbf{C} = \mathbf{I}_2, \qquad \mathbf{D} = \mathbf{0}_{2\times2}. }
$$

Macierz $\mathbf{D}$ jest zerowa, ponieważ napięcie wpływa na prąd przez dynamikę silnika, a nie przez natychmiastowy algebraiczny składnik pomiaru.

Jeżeli wektor stanu obejmuje także prędkość:

$$
\mathbf{x} = \begin{bmatrix} i_d & i_q & \omega_m \end{bmatrix}^T,
$$

a wyjściem pozostają prądy, to:

$$
\mathbf{C} = \begin{bmatrix} 1 & 0 & 0 \\ 0 & 1 & 0 \end{bmatrix}, \qquad \mathbf{D} = \mathbf{0}.
$$

### 3.2. Moment jako wyjście

Moment elektromagnetyczny w modelu ze stałymi indukcyjnościami wynosi:

$$
T_e = \frac{3}{2}p \left[ \psi_f i_q + (L_d - L_q)i_d i_q \right].
$$

Dla SPMSM przy $L_d = L_q$:

$$
T_e = \frac{3}{2}p\psi_f i_q.
$$

Moment jest wtedy liniową funkcją prądów i może być zapisany jako:

$$
T_e = \mathbf{C}_T\mathbf{x}, \qquad \mathbf{C}_T = \begin{bmatrix} 0 & \dfrac{3}{2}p\psi_f \end{bmatrix}, \qquad D_T = 0.
$$

Dla IPMSM moment zawiera iloczyn $i_d i_q$, dlatego nie jest dokładnie opisywany równaniem $\mathbf{y} = \mathbf{C}\mathbf{x} + \mathbf{D}\mathbf{u}$ ze stałymi macierzami. Można użyć modelu nieliniowego albo lokalnie go zlinearyzować.

Niech $\Delta L = L_d - L_q$, a $\bar{\mathbf{x}} = [\bar{i}_d, \bar{i}_q]^T$ będzie punktem pracy. Lokalna linearyzacja momentu ma postać:

$$
T_e \approx \mathbf{C}_T(\bar{\mathbf{x}})\mathbf{x} + b_T,
$$

gdzie:

$$
\mathbf{C}_T(\bar{\mathbf{x}}) = \frac{3}{2}p \begin{bmatrix} \Delta L \, \bar{i}_q & \psi_f + \Delta L \, \bar{i}_d \end{bmatrix},
$$

$$
b_T = T_e(\bar{\mathbf{x}}) - \mathbf{C}_T(\bar{\mathbf{x}})\bar{\mathbf{x}}.
$$

Składnik $b_T$ można uwzględnić jako stałe wyjście albo przez rozszerzenie wektora stanu o stałą równą $1$.

## 4. Równanie mechaniczne

Jeżeli model ma opisywać również dynamikę mechaniczną, należy dodać:

$$
J_m \frac{d\omega_m}{dt} = T_e - T_L - B_m\omega_m, \qquad \frac{d\theta_e}{dt} = p\omega_m,
$$

gdzie $J_m$ jest momentem bezwładności, $T_L$ momentem obciążenia, a $B_m$ współczynnikiem tarcia lepkiego.

Dodanie dynamiki mechanicznej jest przydatne w MPC prędkości lub momentu. Dokładny pełny model jest jednak nieliniowy, m.in. przez iloczyn $i_d i_q$ w równaniu momentu oraz zależność macierzy elektrycznej od $\omega_m$.

## 5. Dyskretyzacja modelu

W szybkiej pętli prądowej prędkość $\omega_e$ jest zwykle mierzona lub estymowana i traktowana jako stała w obrębie jednego okresu próbkowania. Model jest wtedy liniowy względem prądów i napięć, ale zależny od prędkości — można go traktować jako model LPV (*linear parameter-varying*).

Zamrożenie prędkości na całym horyzoncie predykcji jest dodatkowym przybliżeniem. Przy dłuższym horyzoncie można zamiast tego używać przewidywanej trajektorii prędkości.

### 5.1. Metoda Eulera w przód

Stosując przybliżenie:

$$
\dot{\mathbf{x}} \approx \frac{\mathbf{x}_{k+1} - \mathbf{x}_k}{T_s},
$$

otrzymujemy:

$$
\mathbf{x}_{k+1} = \mathbf{A}_d(k)\mathbf{x}_k + \mathbf{B}_d\mathbf{u}_k + \mathbf{g}_d(k),
$$

gdzie:

$$
\mathbf{A}_d(k) = \mathbf{I} + T_s\mathbf{A}_c(\omega_{e,k}),
$$

$$
\mathbf{B}_d = T_s\mathbf{B}_c, \qquad \mathbf{g}_d(k) = T_s\mathbf{g}_c(\omega_{e,k}).
$$

Jawnie:

$$
\mathbf{A}_d(k) = \begin{bmatrix} 1 - \dfrac{T_s R_s}{L_d} & T_s \omega_{e,k}\dfrac{L_q}{L_d} \\ -T_s \omega_{e,k}\dfrac{L_d}{L_q} & 1 - \dfrac{T_s R_s}{L_q} \end{bmatrix},
$$

$$
\mathbf{B}_d = \begin{bmatrix} \dfrac{T_s}{L_d} & 0 \\ 0 & \dfrac{T_s}{L_q} \end{bmatrix}, \qquad \mathbf{g}_d(k) = \begin{bmatrix} 0 \\ -\dfrac{T_s \omega_{e,k}\psi_f}{L_q} \end{bmatrix}.
$$

Równania prądów mają wtedy postać:

$$
\boxed{ \begin{aligned} i_{d,k+1} &= i_{d,k} + \frac{T_s}{L_d} \left(u_{d,k} - R_s i_{d,k} + \omega_{e,k} L_q i_{q,k}\right), \\ i_{q,k+1} &= i_{q,k} + \frac{T_s}{L_q} \left(u_{q,k} - R_s i_{q,k} - \omega_{e,k} (L_d i_{d,k} + \psi_f)\right). \end{aligned} }
$$

Dla wartości własnej $\lambda$ modelu ciągłego metoda Eulera daje biegun dyskretny $1 + T_s\lambda$. Przy zbyt dużym $T_s$ biegun modelu dyskretnego może wypaść poza okrąg jednostkowy, mimo że model ciągły jest stabilny.

### 5.2. Dokładna dyskretyzacja ZOH

Jeśli napięcie, prędkość i składnik addytywny są stałe w okresie próbkowania, dokładna dyskretyzacja ZOH ma postać:

$$
\mathbf{A}_d = e^{\mathbf{A}_c T_s},
$$

$$
\mathbf{B}_d = \int_0^{T_s} e^{\mathbf{A}_c \tau}\mathbf{B}_c \, d\tau, \qquad \mathbf{g}_d = \int_0^{T_s} e^{\mathbf{A}_c \tau}\mathbf{g}_c \, d\tau.
$$

Rozwinięcie macierzy wykładniczej w szereg Taylora może być użyte jako jej przybliżenie, ale nie jest samo w sobie dokładną dyskretyzacją ZOH. Metoda biliniowa Tustina jest inną metodą przybliżoną.

### 5.3. Równanie wyjścia po dyskretyzacji

Dla punktowo próbkowanego wyjścia, przy standardowym modelu stanu, równanie wyjścia zapisujemy jako:

$$
\boxed{ \mathbf{y}_k = \mathbf{C}\mathbf{x}_k + \mathbf{D}\mathbf{u}_k. }
$$

Dla wyjścia prądowego $\mathbf{y}_k = [i_{d,k}, i_{q,k}]^T$ mamy $\mathbf{C} = \mathbf{I}_2$ oraz $\mathbf{D} = \mathbf{0}$. Jeżeli do modelu włącza się dynamikę filtrów pomiarowych, ich stany należy dodać do wektora stanu.

## 6. Postać przyrostowa modelu

Postać przyrostowa może być przydatna, gdy optymalizuje się zmiany napięcia i chce się ograniczyć uchyb ustalony związany ze stałymi zakłóceniami. Definiujemy:

$$
\Delta\mathbf{x}_k = \mathbf{x}_k - \mathbf{x}_{k-1}, \qquad \Delta\mathbf{u}_k = \mathbf{u}_k - \mathbf{u}_{k-1}.
$$

Dla ogólnego dyskretnego modelu:

$$
\mathbf{x}_{k+1} = \mathbf{A}_k\mathbf{x}_k + \mathbf{B}_k\mathbf{u}_k + \mathbf{g}_k,
$$

odjęcie równań z kolejnych chwil daje:

$$
\Delta\mathbf{x}_{k+1} = \mathbf{A}_k\Delta\mathbf{x}_k + (\mathbf{A}_k - \mathbf{A}_{k-1})\mathbf{x}_{k-1} + \mathbf{B}_k\Delta\mathbf{u}_k + (\mathbf{B}_k - \mathbf{B}_{k-1})\mathbf{u}_{k-1} + \Delta\mathbf{g}_k.
$$

Dla stałych macierzy $\mathbf{A}, \mathbf{B}$ wzór upraszcza się do:

$$
\Delta\mathbf{x}_{k+1} = \mathbf{A}\Delta\mathbf{x}_k + \mathbf{B}\Delta\mathbf{u}_k + \Delta\mathbf{g}_k.
$$

Jeśli dodatkowo składnik $\mathbf{g}$ jest stały, to:

$$
\boxed{ \Delta\mathbf{x}_{k+1} = \mathbf{A}\Delta\mathbf{x}_k + \mathbf{B}\Delta\mathbf{u}_k. }
$$

Zależność macierzy $\mathbf{A}$ od prędkości oznacza, że przy zmianie prędkości pojawia się składnik $(\mathbf{A}_k - \mathbf{A}_{k-1})\mathbf{x}_{k-1}$. Nie należy go pomijać, jeśli zmiana prędkości jest istotna.

Dla stałych $\mathbf{A}, \mathbf{B}, \mathbf{g}$ można zdefiniować rozszerzony stan:

$$
\mathbf{z}_k = \begin{bmatrix} \mathbf{x}_k \\ \Delta\mathbf{x}_k \end{bmatrix}
$$

i zapisać:

$$
\mathbf{z}_{k+1} = \underbrace{\begin{bmatrix} \mathbf{I} & \mathbf{A} \\ \mathbf{0} & \mathbf{A} \end{bmatrix}}_{\mathbf{A}_{\Delta}} \mathbf{z}_k + \underbrace{\begin{bmatrix} \mathbf{B} \\ \mathbf{B} \end{bmatrix}}_{\mathbf{B}_{\Delta}} \Delta\mathbf{u}_k.
$$

Wtedy:

$$
\mathbf{x}_{k+1} = \mathbf{x}_k + \mathbf{A}\Delta\mathbf{x}_k + \mathbf{B}\Delta\mathbf{u}_k, \qquad \mathbf{u}_k = \mathbf{u}_{k-1} + \Delta\mathbf{u}_k.
$$

Postać przyrostowa może eliminować wpływ stałego zakłócenia addytywnego z równania różnicowego, ale sama w sobie nie gwarantuje odporności na dowolne błędy parametrów, zmiany prędkości ani nieliniowości falownika.

## 7. Predykcja wielokrokowa

Niech $N_p$ oznacza horyzont predykcji, a $N_c \leq N_p$ — horyzont sterowania. Załóżmy na razie, że $\mathbf{A}_d = \mathbf{A}$, $\mathbf{B}_d = \mathbf{B}$ oraz $\mathbf{g}_d = \mathbf{g}$ są stałe w całym horyzoncie. Po horyzoncie sterowania ostatnie napięcie jest utrzymywane.

Pierwsze kroki predykcji mają postać:

$$
\mathbf{x}_{k+1\vert{}k} = \mathbf{A}\mathbf{x}_k + \mathbf{B}\mathbf{u}_{k\vert{}k} + \mathbf{g},
$$

$$
\mathbf{x}_{k+2\vert{}k} = \mathbf{A}^2\mathbf{x}_k + \mathbf{A}\mathbf{B}\mathbf{u}_{k\vert{}k} + \mathbf{B}\mathbf{u}_{k+1\vert{}k} + (\mathbf{A} + \mathbf{I})\mathbf{g}.
$$

Definiujemy stosy przewidywanych stanów i wejść:

$$
\mathbf{X} = \begin{bmatrix} \mathbf{x}_{k+1\vert{}k} \\ \mathbf{x}_{k+2\vert{}k} \\ \vdots \\ \mathbf{x}_{k+N_p\vert{}k} \end{bmatrix}, \qquad \mathbf{U} = \begin{bmatrix} \mathbf{u}_{k\vert{}k} \\ \mathbf{u}_{k+1\vert{}k} \\ \vdots \\ \mathbf{u}_{k+N_c-1\vert{}k} \end{bmatrix}.
$$

Wtedy:

$$
\boxed{ \mathbf{X} = \boldsymbol{\Phi}\mathbf{x}_k + \boldsymbol{\Gamma}\mathbf{U} + \boldsymbol{\Gamma}_g\mathbf{g}. }
$$

Macierz stanu swobodnego wynosi:

$$
\boldsymbol{\Phi} = \operatorname{col} \left(\mathbf{A}, \mathbf{A}^2, \ldots, \mathbf{A}^{N_p}\right).
$$

Dla $j = 1, \ldots, N_p$ oraz $\ell = 1, \ldots, N_c$ bloki macierzy $\boldsymbol{\Gamma}$ są równe:

* dla $\ell < N_c$:

$$
\boldsymbol{\Gamma}_{j,\ell} = \begin{cases} \mathbf{A}^{j-\ell}\mathbf{B}, & j \geq \ell, \\ \mathbf{0}, & j < \ell, \end{cases}
$$

* dla ostatniego sterowania utrzymywanego po $N_c$:

$$
\boldsymbol{\Gamma}_{j,N_c} = \begin{cases} \displaystyle\sum_{r=0}^{j-N_c} \mathbf{A}^r\mathbf{B}, & j \geq N_c, \\ \mathbf{0}, & j < N_c. \end{cases}
$$

Wpływ stałego składnika $\mathbf{g}$ opisuje:

$$
\boldsymbol{\Gamma}_g = \operatorname{col} \left( \mathbf{I}, \mathbf{I} + \mathbf{A}, \ldots, \sum_{r=0}^{N_p-1}\mathbf{A}^r \right).
$$

Jeżeli prędkość zmienia się istotnie w horyzoncie, należy budować predykcję rekurencyjnie z macierzy $\mathbf{A}_{d,k+j}$. Wtedy użycie potęg jednej zamrożonej macierzy $\mathbf{A}$ jest przybliżeniem.

### 7.1. Predykcja wyjścia

Dla równania wyjścia:

$$
\mathbf{y}_k = \mathbf{C}\mathbf{x}_k + \mathbf{D}\mathbf{u}_k
$$

przewidywane wyjścia spełniają:

$$
\mathbf{y}_{k+j\vert{}k} = \mathbf{C}\mathbf{x}_{k+j\vert{}k} + \mathbf{D}\mathbf{u}_{k+j\vert{}k}.
$$

Po złożeniu ich w wektor:

$$
\mathbf{Y} = (\mathbf{I}_{N_p} \otimes \mathbf{C})\mathbf{X} + (\mathbf{I}_{N_p} \otimes \mathbf{D})\mathbf{U}_y,
$$

gdzie $\mathbf{U}_y$ jest sekwencją wejść wyrównaną czasowo z chwilami wyjścia zgodnie z przyjętą konwencją próbkowania.

Dla typowej pętli prądowej PMSM:

$$
\mathbf{C} = \mathbf{I}_2, \qquad \mathbf{D} = \mathbf{0},
$$

więc:

$$
\mathbf{Y} = \mathbf{X}.
$$

Jeżeli $\mathbf{D} \neq \mathbf{0}$, składnik bezpośredniego przejścia należy uwzględnić w macierzy predykcji wyjścia, zachowując zgodność indeksów wejścia i wyjścia.

W postaci przyrostowej predykcję należy budować z rozszerzonego stanu $\mathbf{z}_k$. Nie wystarczy zastąpić $\mathbf{U}$ przez $\Delta\mathbf{U}$ w macierzy $\boldsymbol{\Gamma}$.

## 8. Funkcja kosztu i optymalizacja

Dla śledzenia wyjścia można zdefiniować:

$$
J = (\mathbf{Y}_{\mathrm{ref}} - \mathbf{Y})^T \mathbf{Q} (\mathbf{Y}_{\mathrm{ref}} - \mathbf{Y}) + (\mathbf{U} - \mathbf{U}_{\mathrm{ref}})^T \mathbf{R} (\mathbf{U} - \mathbf{U}_{\mathrm{ref}}).
$$

Macierz $\mathbf{Q}$ określa wagę błędu wyjścia, a $\mathbf{R}$ — wagę sterowania. Kara na napięcie jest zwykle karą za wysiłek sterowania, a nie bezpośrednim modelem zużycia energii.

Jeśli optymalizowane są przyrosty napięcia, często stosuje się:

$$
J = (\mathbf{Y}_{\mathrm{ref}} - \mathbf{Y})^T \mathbf{Q} (\mathbf{Y}_{\mathrm{ref}} - \mathbf{Y}) + \Delta\mathbf{U}^T \mathbf{R} \Delta\mathbf{U}.
$$

Taka kara ogranicza gwałtowne zmiany napięcia, a nie samo niezerowe napięcie potrzebne do utrzymania prądu.

Zapiszmy predykcję wyjścia jako:

$$
\mathbf{Y} = \mathbf{Y}_{\mathrm{free}} + \boldsymbol{\Gamma}_y\mathbf{U},
$$

gdzie $\boldsymbol{\Gamma}_y$ uwzględnia zarówno wpływ sterowania na stany, jak i ewentualny człon bezpośredni $\mathbf{D}$. Definiujemy:

$$
\mathbf{E}_y = \mathbf{Y}_{\mathrm{ref}} - \mathbf{Y}_{\mathrm{free}}.
$$

Wtedy funkcję kosztu można zapisać jako:

$$
J(\mathbf{U}) = \frac{1}{2}\mathbf{U}^T \mathbf{H} \mathbf{U} + \mathbf{f}^T \mathbf{U} + \mathrm{const},
$$

gdzie:

$$
\mathbf{H} = 2\left( \boldsymbol{\Gamma}_y^T \mathbf{Q} \boldsymbol{\Gamma}_y + \mathbf{R} \right),
$$

$$
\mathbf{f} = -2\boldsymbol{\Gamma}_y^T \mathbf{Q} \mathbf{E}_y - 2\mathbf{R}\mathbf{U}_{\mathrm{ref}}.
$$

Dla pętli prądowej z $\mathbf{C} = \mathbf{I}$ i $\mathbf{D} = 0$ predykcja wyjść jest równa predykcji prądów, więc $\boldsymbol{\Gamma}_y = \boldsymbol{\Gamma}$.

### 8.1. Rozwiązanie bez ograniczeń

Dla $\mathbf{U}_{\mathrm{ref}} = \mathbf{0}$ rozwiązanie nieograniczone ma postać:

$$
\boxed{ \mathbf{U}^* = \left( \boldsymbol{\Gamma}_y^T \mathbf{Q} \boldsymbol{\Gamma}_y + \mathbf{R} \right)^{-1} \boldsymbol{\Gamma}_y^T \mathbf{Q} \mathbf{E}_y. }
$$

Dla niezerowego $\mathbf{U}_{\mathrm{ref}}$:

$$
\mathbf{U}^* = \left( \boldsymbol{\Gamma}_y^T \mathbf{Q} \boldsymbol{\Gamma}_y + \mathbf{R} \right)^{-1} \left( \boldsymbol{\Gamma}_y^T \mathbf{Q} \mathbf{E}_y + \mathbf{R}\mathbf{U}_{\mathrm{ref}} \right).
$$

W metodzie horyzontu przesuwnego stosuje się tylko pierwsze wyliczone sterowanie, po czym obliczenia są powtarzane dla nowych pomiarów.

### 8.2. Ograniczenia napięciowe i prądowe

Dla idealnego falownika dwupoziomowego osiągalny zbiór napięć jest sześciokątem w układzie $\alpha\beta$. W układzie $dq$ zbiór ten obraca się wraz z kątem wirnika. Przy przyjętej amplitudowo niezmienniczej konwencji transformacji Parka koło wpisane w sześciokąt ma promień:

$$
U_{\max} = \frac{V_{dc}}{\sqrt{3}}, \qquad u_d^2 + u_q^2 \leq U_{\max}^2.
$$

Jest to konserwatywne ograniczenie pracy liniowej SVPWM; dokładny zbiór napięć jest sześciokątem.

Typowe ograniczenia obejmują:

$$
\mathbf{u}_{k+j\vert{}k} \in \mathcal{U}_{\mathrm{inv}}(V_{dc}, \theta_e), \qquad \mathbf{x}_{k+j\vert{}k} \in \mathcal{X},
$$

a w szczególności:

$$
i_d^2 + i_q^2 \leq I_{\max}^2.
$$

Ograniczenia kołowe są wypukłymi ograniczeniami stożkowymi. Их uwzględnienie prowadzi do wypukłego QCQP lub SOCP. Zastąpienie koła wielokątem daje liniowe nierówności i zadanie QP. Wielokąt wpisany w koło jest konserwatywnym przybliżeniem.

Ograniczenia falownika można także opisać dokładnie za pomocą liniowych nierówności sześciokąta. W układzie $dq$ ich orientacja zależy wtedy od kąta elektrycznego.

Rzutowanie rozwiązania nieograniczonego na koło napięć jest prostą metodą ochrony przed przekroczeniem limitu, ale nie jest równoważne rozwiązaniu MPC z ograniczeniami. W regulatorze przyrostowym ograniczenia należy nakładać na napięcie bezwzględne, które jest sumą poprzedniego napięcia i skumulowanych przyrostów.

## 9. Kompensacja opóźnienia obliczeniowego

Jeśli napięcie wyliczone z pomiarów w próbce $k$ zostanie przyłożone dopiero w próbce $k+1$, regulator powinien uwzględnić to opóźnienie.

Najpierw oblicza się przewidywany stan po napięciu aktualnie realizowanym przez falownik:

$$
\hat{\mathbf{x}}_{k+1\vert{}k} = \mathbf{A}_{d,k}\mathbf{x}_k + \mathbf{B}_d\mathbf{u}_{\mathrm{act},k} + \mathbf{g}_{d,k}.
$$

Następnie wykorzystuje się $\hat{\mathbf{x}}_{k+1\vert{}k}$ jako stan początkowy optymalizacji i wyznacza sterowania dla chwil, w których nowe polecenia mogą być już zastosowane.

W modelu należy używać napięcia faktycznie realizowanego przez falownik, a nie tylko napięcia zadanego. Dokładne indeksowanie zależy od chwili próbkowania prądu i aktualizacji PWM.

## 10. Odmiany CCS-MPC dla PMSM

Poniższe kategorie nie są rozłączne. Regulator może na przykład jednocześnie używać modelu przyrostowego, rozwiązywać QP online i korzystać z obserwatora zakłóceń.

### 10.1. Odmiany modelu

* **Model** $dq$**:** najczęściej stosowany w pętli prądowej; zawiera jawne sprzężenia zależne od $\omega_e$.

* **Model** $\alpha\beta$**:** wygodny przy modelowaniu falownika, którego zbiór napięć jest stałym sześciokątem w tym układzie. Przy saliencji macierz indukcyjności zależy od kąta wirnika.

* **Model ze stałymi** $L_d, L_q$**:** prosty model liniowy względem prądów przy ustalonej prędkości.

* **Model z mapami strumieni:** uwzględnia nasycenie i sprzężenie magnetyczne.

* **Model prądowy:** przewiduje $i_d, i_q$, a prędkość jest mierzona lub estymowana. Jest typowy dla szybkiej pętli prądowej.

* **Pełny model elektromechaniczny:** obejmuje także prędkość i moment; jest użyteczny w MPC prędkości lub momentu, ale w pełnej postaci jest nieliniowy.

* **Dyskretne wersje modelu:** Euler, dokładny ZOH, Tustin albo całkowanie numeryczne.

### 10.2. Deadbeat predictive current control

Dla dyskretnego modelu:

$$
\mathbf{x}_{k+1} = \mathbf{A}_d\mathbf{x}_k + \mathbf{B}_d\mathbf{u}_k + \mathbf{g}_d
$$

napięcie deadbeat, które ma doprowadzić prąd do wartości zadanej w następnej próbce, wynosi:

$$
\mathbf{u}_k^* = \mathbf{B}_d^{-1} \left( \mathbf{x}_{\mathrm{ref},k+1} - \mathbf{A}_d\mathbf{x}_k - \mathbf{g}_d \right),
$$

jeśli $\mathbf{B}_d$ jest odwracalna.

Dla modelu Eulera:

$$
\begin{aligned} u_d^* &= R_s i_d - \omega_e L_q i_q + \frac{L_d}{T_s} (i_{d,\mathrm{ref},k+1} - i_d), \\ u_q^* &= R_s i_q + \omega_e (L_d i_d + \psi_f) + \frac{L_q}{T_s} (i_{q,\mathrm{ref},k+1} - i_q). \end{aligned}
$$

Deadbeat bywa traktowany jako szczególny przypadek jednokrokowego, nieograniczonego sterowania predykcyjnego, ale w literaturze często jest klasyfikowany osobno. Jest prosty obliczeniowo, lecz wrażliwy na błędy modelu, szum pomiarowy i nasycenie napięcia.

### 10.3. Nieograniczone wielokrokowe CCS-MPC

Dla liniowego modelu i kwadratowej funkcji kosztu rozwiązanie jest analityczne. Jest to wariant lekki obliczeniowo, ale ograniczenia falownika i prądu nie są uwzględniane bezpośrednio w optymalizacji. Późniejsze nasycenie napięcia może dać gorszy rezultat niż rozwiązanie MPC z ograniczeniami.

### 10.4. CCS-MPC z QP rozwiązywanym online

W każdym okresie próbkowania rozwiązywane jest zadanie QP z ograniczeniami liniowymi, np. wielokątnymi ograniczeniami napięcia i prądu. Umożliwia to uwzględnianie ograniczeń bezpośrednio w predykcji.

Czas obliczeń zależy od procesora, rozmiaru problemu, liczby ograniczeń, solvera i jego zachowania w najgorszym przypadku. Nie ma jednej uniwersalnej wartości czasu wykonania dla danego wariantu.

### 10.5. Explicit MPC

Zadanie parametryczne rozwiązuje się offline, a regulator zapisuje jako odcinkowo-afiniczną funkcję w regionach przestrzeni parametrów. W czasie rzeczywistym wyszukuje się aktywny region.

Zaletą jest mały koszt obliczeń online. Wadami mogą być duża liczba regionów, duże wymagania pamięciowe i konieczność uwzględnienia zmian $\omega_e$, $V_{dc}$ lub parametrów modelu w parametryzacji albo przez harmonogramowanie rozwiązań.

### 10.6. Struktury pętli

* **Kaskadowe CCS-MPC:** CCS-MPC pracuje w wewnętrznej pętli prądowej, a nadrzędna pętla prędkości może korzystać z klasycznego regulatora PI. Regulator nadrzędny wyznacza referencje prądowe.

* **Jednopętlowe MPC prędkości lub momentu:** optymalizuje równocześnie prądy i wielkość mechaniczną. Dokładny model jest nieliniowy, więc bez linearyzacji zwykle otrzymuje się NMPC, a nie standardowe QP. MTPA, osłabianie pola i MTPV trzeba uwzględnić w generatorze referencji, modelu, funkcji kosztu lub ograniczeniach.

### 10.7. Wersje odporne i offset-free

* **MPC przyrostowe:** optymalizuje $\Delta\mathbf{u}$. Może eliminować uchyb wywołany stałym zakłóceniem addytywnym w odpowiednich warunkach, ale nie gwarantuje odporności na wszystkie błędy modelu.

* **MPC z obserwatorem zakłóceń:** rozszerza model o zakłócenie, np.:
  

  $$
  \mathbf{x}_{k+1} = \mathbf{A}_{\mathrm{nom}}\mathbf{x}_k + \mathbf{B}_{\mathrm{nom}}\mathbf{u}_k + \mathbf{g}_{\mathrm{nom},k} + \mathbf{w}_k, \qquad \mathbf{w}_{k+1} = \mathbf{w}_k.
  $$

  
  Obserwator, np. ESO, obserwator Luenbergera lub filtr Kalmana, estymuje $\mathbf{w}_k$, a estymata jest uwzględniana w predykcji.

* **MPC adaptacyjne:** aktualizuje parametry modelu, np. $R_s, L_d, L_q$, albo mapy strumieni.

* **Robust MPC:** jawnie uwzględnia niepewność parametrów i zakłócenia; może wymagać większej mocy obliczeniowej.

* **Model-free lub ultra-local MPC:** używa krótkookresowego modelu, np.:
  

  $$
  \frac{d\mathbf{i}}{dt} = \mathbf{F} + \boldsymbol{\alpha}\mathbf{u},
  $$

  
  w którym $\mathbf{F}$ jest estymowane z pomiarów. Skuteczność zależy od jakości estymacji i doboru $\boldsymbol{\alpha}$.

## 11. Praktyczne podsumowanie

Dla typowej pętli prądowej PMSM model można zapisać jako:

$$
\boxed{ \begin{aligned} \mathbf{x}_{k+1} &= \mathbf{A}_d(\omega_{e,k})\mathbf{x}_k + \mathbf{B}_d\mathbf{u}_k + \mathbf{g}_d(\omega_{e,k}), \\ \mathbf{y}_k &= \mathbf{C}\mathbf{x}_k + \mathbf{D}\mathbf{u}_k, \\ \mathbf{C} &= \mathbf{I}_2, \qquad \mathbf{D} = \mathbf{0}_{2\times2}, \end{aligned} }
$$

gdzie:

$$
\mathbf{x}_k = \mathbf{y}_k = \begin{bmatrix} i_{d,k} \\ i_{q,k} \end{bmatrix}, \qquad \mathbf{u}_k = \begin{bmatrix} u_{d,k} \\ u_{q,k} \end{bmatrix}.
$$

W tym najczęściej stosowanym przypadku wyjście jest równe stanowi. Zapis $\mathbf{y} = \mathbf{C}\mathbf{x} + \mathbf{D}\mathbf{u}$ pozostaje jednak użyteczny, gdy stan zawiera dodatkowe zmienne, wyjściem jest moment lub prędkość, albo model ma zostać rozszerzony o filtry i inne dynamiki.

### Nieograniczone wielokrokowe CCS-MPC

#### Związek z rozdziałem 7

Rozdział 7 wyprowadza model predykcyjny: pokazuje, jak obliczyć przyszłe stany i wyjścia silnika dla zadanej sekwencji napięć. W tym podrozdziale wykorzystujemy tę predykcję do wyznaczenia optymalnej sekwencji sterowań.

W skrócie:

1. Rozdział 7 odpowiada na pytanie: „Jakie prądy przewiduję dla zadanej sekwencji napięć?”.
2. Funkcja kosztu określa, które przewidywane prądy i napięcia są pożądane.
3. Nieograniczone CCS-MPC wyznacza analitycznie sekwencję napięć minimalizującą tę funkcję kosztu.

Nie jest to więc nowy model PMSM, lecz sposób wykorzystania modelu i macierzy predykcji z rozdziału 7.

---

#### 1. Model dyskretny i sekwencja sterowań

Przyjmujemy dyskretny model PMSM:

$$\mathbf{x}_{k+1} = \mathbf{A}\mathbf{x}_k + \mathbf{B}\mathbf{u}_k + \mathbf{g},$$

gdzie

$$\mathbf{x}_k = \begin{bmatrix} i_{d,k} \\ i_{q,k} \end{bmatrix}, \qquad \mathbf{u}_k = \begin{bmatrix} u_{d,k} \\ u_{q,k} \end{bmatrix}.$$

W typowej pętli prądowej wyjściem są prądy:

$$\mathbf{y}_k = \mathbf{C}\mathbf{x}_k + \mathbf{D}\mathbf{u}_k, \qquad \mathbf{C} = \mathbf{I}_2, \quad \mathbf{D} = \mathbf{0}.$$

Zatem $\mathbf{y}_k = \mathbf{x}_k$. W dalszych wzorach używamy ogólnego oznaczenia wyjścia $\mathbf{y}$, ale dla pętli prądowej jest ono po prostu równe wektorowi prądów.

Niech:
- $N_p$ — horyzont predykcji,
- $N_c \leq N_p$ — horyzont sterowania,
- $\mathbf{U}$ — wektor napięć optymalizowanych w bieżącej próbce.

Przyjmujemy konwencję, że po horyzoncie sterowania ostatnie napięcie jest utrzymywane:

$$\mathbf{U} = \begin{bmatrix} \mathbf{u}_{k|k} \\ \mathbf{u}_{k+1|k} \\ \vdots \\ \mathbf{u}_{k+N_c-1|k} \end{bmatrix}.$$

---

#### 2. Przykład predykcji dwupróbkowej

Dla $N_p = N_c = 2$ kolejne stany są przewidywane jako

$$\mathbf{x}_{k+1|k} = \mathbf{A}\mathbf{x}_k + \mathbf{B}\mathbf{u}_{k|k} + \mathbf{g},$$

$$\mathbf{x}_{k+2|k} = \mathbf{A}^2\mathbf{x}_k + \mathbf{A}\mathbf{B}\mathbf{u}_{k|k} + \mathbf{B}\mathbf{u}_{k+1|k} + (\mathbf{A}+\mathbf{I})\mathbf{g}.$$

Po złożeniu równań:

$$\begin{bmatrix} \mathbf{x}_{k+1|k} \\ \mathbf{x}_{k+2|k} \end{bmatrix} = \begin{bmatrix} \mathbf{A} \\ \mathbf{A}^2 \end{bmatrix} \mathbf{x}_k + \begin{bmatrix} \mathbf{B} & \mathbf{0} \\ \mathbf{A}\mathbf{B} & \mathbf{B} \end{bmatrix} \begin{bmatrix} \mathbf{u}_{k|k} \\ \mathbf{u}_{k+1|k} \end{bmatrix} + \begin{bmatrix} \mathbf{I} \\ \mathbf{A}+\mathbf{I} \end{bmatrix} \mathbf{g}.$$

Jest to szczególny przypadek macierzy predykcji wyprowadzonych w rozdziale 7.

---

#### 3. Ogólna postać predykcji

Dla horyzontu $N_p$ predykcję stanów zapisujemy jako

$$\mathbf{X} = \boldsymbol{\Phi}\mathbf{x}_k + \boldsymbol{\Gamma}\mathbf{U} + \boldsymbol{\Gamma}_g\mathbf{g},$$

gdzie

$$\mathbf{X} = \begin{bmatrix} \mathbf{x}_{k+1|k} \\ \mathbf{x}_{k+2|k} \\ \vdots \\ \mathbf{x}_{k+N_p|k} \end{bmatrix}.$$

Macierze $\boldsymbol{\Phi}$, $\boldsymbol{\Gamma}$ i $\boldsymbol{\Gamma}_g$ są zdefiniowane w rozdziale 7. Ich znaczenie jest następujące:
- $\boldsymbol{\Phi}\mathbf{x}_k$ opisuje odpowiedź swobodną wynikającą z aktualnego stanu,
- $\boldsymbol{\Gamma}\mathbf{U}$ opisuje wpływ przyszłych napięć,
- $\boldsymbol{\Gamma}_g\mathbf{g}$ opisuje wpływ stałego składnika addytywnego modelu, w tym składnika związanego z BEMF.

Definiujemy odpowiedź swobodną:

$$\mathbf{X}_{\mathrm{free}} = \boldsymbol{\Phi}\mathbf{x}_k + \boldsymbol{\Gamma}_g\mathbf{g}.$$

Wtedy

$$\mathbf{X} = \mathbf{X}_{\mathrm{free}} + \boldsymbol{\Gamma}\mathbf{U}.$$

Dla wyjścia

$$\mathbf{y}_k = \mathbf{C}\mathbf{x}_k$$

wektor przewidywanych wyjść ma postać

$$\mathbf{Y} = (\mathbf{I}_{N_p} \otimes \mathbf{C})\mathbf{X}.$$

Wobec tego

$$\mathbf{Y} = \mathbf{Y}_{\mathrm{free}} + \boldsymbol{\Gamma}_y\mathbf{U},$$

gdzie

$$\mathbf{Y}_{\mathrm{free}} = (\mathbf{I}_{N_p} \otimes \mathbf{C})\mathbf{X}_{\mathrm{free}}, \qquad \boldsymbol{\Gamma}_y = (\mathbf{I}_{N_p} \otimes \mathbf{C})\boldsymbol{\Gamma}.$$

Dla typowej pętli prądowej PMSM, gdzie $\mathbf{C} = \mathbf{I}_2$ i $\mathbf{D} = \mathbf{0}$, mamy po prostu

$$\mathbf{Y} = \mathbf{X}, \qquad \boldsymbol{\Gamma}_y = \boldsymbol{\Gamma}.$$

Jeśli $\mathbf{D} \neq \mathbf{0}$, wpływ bezpośredni wejścia na wyjście należy dodatkowo uwzględnić w macierzy predykcji wyjść, z zachowaniem właściwego indeksowania wejść i wyjść.

---

#### 4. Funkcja kosztu

Niech referencja wyjścia w całym horyzoncie wynosi

$$\mathbf{Y}_{\mathrm{ref}} = \begin{bmatrix} \mathbf{y}_{\mathrm{ref},k+1} \\ \mathbf{y}_{\mathrm{ref},k+2} \\ \vdots \\ \mathbf{y}_{\mathrm{ref},k+N_p} \end{bmatrix}.$$

Nieograniczone wielokrokowe CCS-MPC minimalizuje funkcję kosztu

$$J(\mathbf{U}) = (\mathbf{Y}_{\mathrm{ref}}-\mathbf{Y})^T \mathbf{Q} (\mathbf{Y}_{\mathrm{ref}}-\mathbf{Y}) + (\mathbf{U}-\mathbf{U}_{\mathrm{ref}})^T \mathbf{R}_u (\mathbf{U}-\mathbf{U}_{\mathrm{ref}}),$$

gdzie:
- $\mathbf{Q} \succeq 0$ waży błąd śledzenia,
- $\mathbf{R}_u \succeq 0$ waży odchylenie napięć od napięcia odniesienia,
- $\mathbf{U}_{\mathrm{ref}}$ może zawierać napięcie feedforward.

Indeks $u$ w $\mathbf{R}_u$ odróżnia tę macierz wag od rezystancji stojana $R_s$.

Definiujemy błąd odpowiedzi swobodnej:

$$\mathbf{E} = \mathbf{Y}_{\mathrm{ref}} - \mathbf{Y}_{\mathrm{free}}.$$

Ponieważ

$$\mathbf{Y} = \mathbf{Y}_{\mathrm{free}} + \boldsymbol{\Gamma}_y\mathbf{U},$$

otrzymujemy

$$\mathbf{Y}_{\mathrm{ref}}-\mathbf{Y} = \mathbf{E} - \boldsymbol{\Gamma}_y\mathbf{U}.$$

Po podstawieniu do funkcji kosztu:

$$J(\mathbf{U}) = (\mathbf{E}-\boldsymbol{\Gamma}_y\mathbf{U})^T \mathbf{Q} (\mathbf{E}-\boldsymbol{\Gamma}_y\mathbf{U}) + (\mathbf{U}-\mathbf{U}_{\mathrm{ref}})^T \mathbf{R}_u (\mathbf{U}-\mathbf{U}_{\mathrm{ref}}).$$

---

#### 5. Postać kwadratowa i rozwiązanie analityczne

Po rozwinięciu funkcja kosztu przyjmuje postać

$$J(\mathbf{U}) = \frac{1}{2}\mathbf{U}^T\mathbf{H}\mathbf{U} + \mathbf{f}^T\mathbf{U} + \mathrm{const},$$

gdzie

$$\mathbf{H} = 2\left(\boldsymbol{\Gamma}_y^T \mathbf{Q} \boldsymbol{\Gamma}_y + \mathbf{R}_u\right),$$

$$\mathbf{f} = -2\boldsymbol{\Gamma}_y^T\mathbf{Q}\mathbf{E} - 2\mathbf{R}_u\mathbf{U}_{\mathrm{ref}}.$$

Warunek minimum bez ograniczeń wynosi

$$\nabla_{\mathbf{U}}J = \mathbf{H}\mathbf{U} + \mathbf{f} = \mathbf{0}.$$

Jeśli $\mathbf{H}$ jest odwracalna, rozwiązaniem jest

$$\mathbf{U}^* = -\mathbf{H}^{-1}\mathbf{f}.$$

Po podstawieniu $\mathbf{H}$ i $\mathbf{f}$:

$$\mathbf{U}^* = \left(\boldsymbol{\Gamma}_y^T \mathbf{Q} \boldsymbol{\Gamma}_y + \mathbf{R}_u\right)^{-1} \left(\boldsymbol{\Gamma}_y^T\mathbf{Q}\mathbf{E} + \mathbf{R}_u\mathbf{U}_{\mathrm{ref}}\right).$$

Dla $\mathbf{U}_{\mathrm{ref}} = \mathbf{0}$:

$$\mathbf{U}^* = \left(\boldsymbol{\Gamma}_y^T \mathbf{Q} \boldsymbol{\Gamma}_y + \mathbf{R}_u\right)^{-1} \boldsymbol{\Gamma}_y^T\mathbf{Q}\mathbf{E}.$$

W praktycznej implementacji nie trzeba jawnie obliczać macierzy odwrotnej. Lepiej rozwiązać układ liniowy

$$\mathbf{H}\mathbf{U}^* = -\mathbf{f}.$$

Jeżeli $\mathbf{R}_u \succ 0$, to zwykle $\mathbf{H} \succ 0$, a rozwiązanie jest jednoznaczne. Jeśli $\mathbf{R}_u = \mathbf{0}$, odwracalność zależy od $\boldsymbol{\Gamma}_y^T\mathbf{Q}\boldsymbol{\Gamma}_y$. Gdy macierz jest osobliwa, można użyć pseudoodwrotności albo dodać niewielką regularyzację.

---

#### 6. Realizacja sterowania z horyzontem przesuwnym

Sekwencja $\mathbf{U}^*$ zawiera napięcia na cały horyzont, ale do falownika przekazuje się tylko pierwsze napięcie:

$$\mathbf{u}_{k}^* = \begin{bmatrix} \mathbf{I}_2 & \mathbf{0} & \cdots & \mathbf{0} \end{bmatrix} \mathbf{U}^*.$$

Następnie:
1. napięcie jest ograniczane do zbioru osiągalnego przez falownik, jeśli zastosowano zewnętrzny blok nasycenia;
2. napięcie jest przekazywane do PWM/SVPWM;
3. w kolejnej próbce pobierane są nowe pomiary;
4. macierze predykcji i funkcja kosztu są aktualizowane;
5. problem jest rozwiązywany ponownie.

Pozostałe elementy obliczonej sekwencji $\mathbf{U}^*$ nie są bezpośrednio realizowane — w następnej próbce regulator wyznacza nową sekwencję na podstawie nowych pomiarów.

---

#### 7. Co oznacza „nieograniczone”?

„Nieograniczone” oznacza, że zadanie optymalizacji nie zawiera jawnych nierówności, takich jak

$$\mathbf{u}_{k+j|k} \in \mathcal{U}_{\mathrm{inv}}, \qquad \mathbf{x}_{k+j|k} \in \mathcal{X}.$$

Nie oznacza to, że falownik może fizycznie wygenerować dowolne napięcie. Optymalizator może wyznaczyć napięcie poza osiągalnym sześciokątem falownika albo trajektorię prądu przekraczającą limit silnika.

W praktyce często dodaje się po optymalizacji zewnętrzne nasycenie:

$$\mathbf{u}_{\mathrm{act}} = \Pi_{\mathcal{U}_{\mathrm{inv}}}(\mathbf{u}_{k}^{*}),$$

gdzie $\Pi_{\mathcal{U}_{\mathrm{inv}}}$ oznacza rzutowanie na zbiór napięć osiągalnych. Jest to proste rozwiązanie, ale nie jest równoważne uwzględnieniu ograniczeń w samym MPC. Po nasyceniu falownik realizuje inne napięcie, niż zakładała predykcja, więc przewidywane prądy mogą być błędne. Nasycenie nie gwarantuje też zachowania limitu prądu.

Jeśli ograniczenia są często aktywne, lepszym rozwiązaniem może być CCS-MPC z ograniczeniami rozwiązywanymi jako QP lub wypukły problem stożkowy.

---

#### 8. Dobór napięcia odniesienia i wag

Jeżeli $\mathbf{R}_u \neq \mathbf{0}$ i $\mathbf{U}_{\mathrm{ref}} = \mathbf{0}$, optymalizator karze za samo użycie napięcia. Może to prowadzić do kompromisu między małym błędem prądu a małym napięciem, a tym samym do błędu ustalonego.

Dla stałych prądów zadanych napięcie stanu ustalonego można oszacować z równań PMSM:

$$u_{d,\mathrm{ff}} = R_s i_d^* - \omega_e L_q i_q^*,$$

$$u_{q,\mathrm{ff}} = R_s i_q^* + \omega_e(L_d i_d^* + \psi_f).$$

Taki sygnał feedforward może posłużyć do zbudowania $\mathbf{U}_{\mathrm{ref}}$. Inną możliwością jest kara na przyrosty napięcia zamiast na napięcia bezwzględne.

Kara na przyrosty ma postać

$$J_{\Delta u} = \Delta\mathbf{U}^T \mathbf{R}_{\Delta u} \Delta\mathbf{U}.$$

Jeśli zmiennymi optymalizowanymi są przyrosty, trzeba zbudować predykcję w tych zmiennych — na przykład użyć rozszerzonego modelu z rozdziału o postaci przyrostowej. Nie wystarczy mechanicznie zastąpić $\mathbf{U}$ przez $\Delta\mathbf{U}$ we wzorze dla modelu pozycyjnego.

---

#### 9. Związek z deadbeat predictive current control

Deadbeat można interpretować jako szczególny przypadek jednokrokowego, nieograniczonego sterowania predykcyjnego.

Dla

$$N_p = N_c = 1, \qquad \mathbf{C} = \mathbf{I}, \qquad \mathbf{D} = \mathbf{0}, \qquad \mathbf{R}_u = \mathbf{0},$$

oraz odwracalnej macierzy $\mathbf{B}$, napięcie zapewniające dokładne osiągnięcie referencji w następnym kroku wynosi

$$\mathbf{u}_k^* = \mathbf{B}^{-1} \left(\mathbf{x}_{\mathrm{ref},k+1} - \mathbf{A}\mathbf{x}_k - \mathbf{g}\right).$$

Dla $N_p > 1$ regulator nie dąży jedynie do osiągnięcia referencji w następnej próbce. Optymalizuje przyszłą trajektorię na całym horyzoncie i uwzględnia wpływ bieżącego napięcia na kolejne stany.

---

#### 10. Podsumowanie relacji do rozdziałów

- **Rozdział 7 — predykcja:** dostarcza $\boldsymbol{\Phi}$, $\boldsymbol{\Gamma}$ i model przewidywanych wyjść.
- **Rozdział o funkcji kosztu:** określa wagi śledzenia i sterowania.
- **Ten podrozdział:** łączy predykcję z funkcją kosztu i wyprowadza analityczne rozwiązanie bez ograniczeń.
- **Rozdział 10.3 — klasyfikacja:** powinien jedynie krótko opisać ten wariant i odesłać do niniejszego rozwinięcia.