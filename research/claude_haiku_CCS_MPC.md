# Kompleksowe opracowanie: sterowanie PMSM metodą CCS-MPC

## 0. Konwencje, zakres i status źródeł

**Zakres.** Opracowanie prowadzi od modelu PMSM w układzie d-q, przez teorię MPC i wyprowadzenie algorytmów CCS-MPC dla prądów (oraz wariantów z prędkością), do wymagań implementacyjnych na STM32G4, identyfikacji parametrów i porównania z FOC. Liczby podawane w przykładach są ilustracyjne. Szacunki czasu wykonania mają rząd wielkości i wymagają pomiaru na docelowym sprzęcie.

**Oznaczenia etykiet.** Przy istotnych elementach stosuję oznaczenia:
- **[T]** – wynika bezpośrednio z teorii (sterowania, optymalizacji, teorii systemów),
- **[P]** – decyzja projektowa, którą inżynier podejmuje świadomie,
- **[U]** – uproszczenie stosowane w praktyce, którego konsekwencje trzeba ocenić.

**Status źródeł.** Bibliografię (rozdział 12) dobrałem z wiedzy o literaturze. Podaję DOI tylko tam, gdzie jestem względnie pewny; pozostałe pola należy uzupełnić po sprawdzeniu w IEEE Xplore, ScienceDirect lub Scopus. Dla publikacji wskazanych w specyfikacji jako „Abu-Ali i współautorzy” nie potrafię jednoznacznie zweryfikować tytułów ani danych bibliograficznych, więc ich nie podaję. Możliwe, że chodzi o prace z grupy Abu-Rub (IEEE Trans. Ind. Electron. / IEEE Ind. Electron. Mag.) dotyczące predykcyjnego sterowania napędami. Proszę to sprawdzić samodzielnie.

**Konwencje.**

| Symbol | Znaczenie | Jednostka |
|---|---|---|
| $R_s$ | rezystancja uzwojenia fazy | Ω |
| $L_d, L_q$ | indukcyjności osi d i q | H |
| $\psi_f$ | strumień skojarzony magnesów trwałych (amplituda, transformacja niezmiennicza amplitudowo) | Wb |
| $p$ | liczba par biegunów | – |
| $\theta_m, \omega_m$ | położenie i prędkość mechaniczna | rad, rad/s |
| $\theta_e = p\,\theta_m$, $\omega_e = p\,\omega_m$ | położenie i prędkość elektryczna | rad, rad/s |
| $J, B$ | moment bezwładności, współczynnik tarcia lepkiego | kg·m², N·m·s |
| $T_e, T_L$ | moment elektromagnetyczny, moment obciążenia | N·m |
| $v_{abc}$ | napięcia fazowe względem punktu gwiazdowego | V |
| $v_{a0}, v_{b0}, v_{c0}$ | napięcia gałęzi falownika względem środka szyny DC | V |
| $V_{dc}$ | napięcie magistrali DC | V |
| $\mathbf{x}$, $\mathbf{u}$ | wektor stanu i sterowania (w zależności od wariantu) | – |
| $T_s$ | okres próbkowania (sterowania) | s |
| $k$ | indeks chwili próbkowania, $t = kT_s$ | – |
| $\mathbf{Q}, \mathbf{W}, \mathbf{W}_\Delta$ | macierze wag: stanu, sterowania, zmian sterowania | – |

**Transformacje.** Przyjmuję transformację niezmienniczą amplitudowo (Clarke/Park z czynnikiem 2/3), co jest typowe w sterowaniu napędami [Krause i in., 2013]:

$$
\mathbf{T}_{\alpha\beta}=\frac{2}{3}\begin{bmatrix}1&-\tfrac12&-\tfrac12\\0&\tfrac{\sqrt3}{2}&-\tfrac{\sqrt3}{2}\end{bmatrix},\qquad
\mathbf{T}_{\alpha\beta}^{-1}=\begin{bmatrix}1&0\\-\tfrac12&\tfrac{\sqrt3}{2}\\-\tfrac12&-\tfrac{\sqrt3}{2}\end{bmatrix}
$$

$$
\mathbf{R}(\theta_e)=\begin{bmatrix}\cos\theta_e&\sin\theta_e\\-\sin\theta_e&\cos\theta_e\end{bmatrix}
$$

Wektor $\mathbf{x}_{dq}=\mathbf{R}(\theta_e)\mathbf{x}_{\alpha\beta}$. Oś d jest zorientowana wzdłuż strumienia magnesów. Dla symetrycznego układu bez przewodu zerowego składowa zerowa jest równa zeru. Macierz $\mathbf{T}_{\alpha\beta}$ anuluje wspólną składową (wektor $(1,1,1)^T$ jest w jej jądrze), więc napięcia $v_{\alpha\beta}$ obliczone z napięć gałęzi $v_{a0},v_{b0},v_{c0}$ są identyczne z napięciami względem punktu gwiazdowego. To uzasadnia użycie napięć gałęziowych w modulacji [T].

---

## 1. Model matematyczny PMSM w układzie d-q

### 1.1 Równania napięciowe w osiach fazowych

Dla uzwojenia połączonego w gwiazdę (bez przewodu zerowego) i zakładając symetrię:

$$
\mathbf{v}_{abc}=R_s\,\mathbf{i}_{abc}+\frac{d\boldsymbol{\lambda}_{abc}}{dt}, \tag{1.1}
$$

gdzie $\boldsymbol{\lambda}_{abc}$ to wektor strumieni skojarzonych z uzwojeniami. Strumień składa się z części pochodzącej od prądów i części pochodzącej od magnesów:

$$
\boldsymbol{\lambda}_{abc}=\mathbf{L}_{abc}(\theta_e)\,\mathbf{i}_{abc}+\psi_f\begin{bmatrix}\cos\theta_e\\\cos(\theta_e-\tfrac{2\pi}{3})\\\cos(\theta_e+\tfrac{2\pi}{3})\end{bmatrix}. \tag{1.2}
$$

Macierz indukcyjności $\mathbf{L}_{abc}(\theta_e)$ zależy od położenia wirnika, gdy występuje anizotropia magnetyczna (IPMSM). Dla SPMSM jest praktycznie stała.

### 1.2 Przejście do układu d-q

Stosuję transformację wprowadzoną w sekcji 0. Najpierw transformuję (1.1) do osi $\alpha\beta$:

$$
\mathbf{v}_{\alpha\beta}=R_s\,\mathbf{i}_{\alpha\beta}+\frac{d\boldsymbol{\lambda}_{\alpha\beta}}{dt}.
$$

Następnie wykonuję obrót o $\theta_e$. Pochodna macierzy obrotu:

$$
\frac{d\mathbf{R}}{d\theta}=\begin{bmatrix}-\sin\theta&\cos\theta\\-\cos\theta&-\sin\theta\end{bmatrix}=\mathbf{K}\mathbf{R}(\theta),\qquad \mathbf{K}=\begin{bmatrix}0&1\\-1&0\end{bmatrix}.
$$

Różniczkując $\boldsymbol{\lambda}_{dq}=\mathbf{R}\boldsymbol{\lambda}_{\alpha\beta}$ po czasie i przy $\dot\theta_e=\omega_e$:

$$
\frac{d\boldsymbol{\lambda}_{dq}}{dt}=\mathbf{R}\frac{d\boldsymbol{\lambda}_{\alpha\beta}}{dt}+\omega_e\mathbf{K}\boldsymbol{\lambda}_{dq}
\quad\Rightarrow\quad
\mathbf{v}_{dq}=R_s\mathbf{i}_{dq}+\frac{d\boldsymbol{\lambda}_{dq}}{dt}-\omega_e\mathbf{K}\boldsymbol{\lambda}_{dq}.
$$

Ponieważ $\mathbf{K}\boldsymbol{\lambda}=[\lambda_q,\,-\lambda_d]^T$, po rozpisaniu na składowe otrzymujemy:

$$
\boxed{\;v_d=R_s i_d+\frac{d\lambda_d}{dt}-\omega_e\lambda_q,\qquad v_q=R_s i_q+\frac{d\lambda_q}{dt}+\omega_e\lambda_d\;} \tag{1.3}
$$

Człony $\omega_e\lambda$ są napięciami indukowanymi przez ruch wirnika (siły elektromotoryczne rotacji). Stanowią źródło sprzężeń krzyżowych między osiami [T].

### 1.3 Strumienie i indukcyjności; SPMSM vs IPMSM

**Strumienie w osiach dq.** Przy ortogonalnej transformacji i wyrównaniu osi d z magnesami:

$$
\lambda_d=L_d i_d+\psi_f,\qquad \lambda_q=L_q i_q. \tag{1.4}
$$

Składowa $\psi_f$ pojawia się tylko w osi d, ponieważ magnesy są wyrównane z d.

**Skąd biorą się $L_d$ i $L_q$.** Macierz indukcyjności w osiach $\alpha\beta$ (z pominięciem składowej zależnej od prądu z magnesów) ma postać $\mathbf{L}_{\alpha\beta}(\theta_e)=\mathbf{T}\mathbf{L}\mathbf{T}^{-1}$. Dla anizotropii pierwszego rzędu, tj. zależności od $2\theta_e$, przyjmujemy ogólną postać:

$$
\mathbf{L}_{\alpha\beta}(\theta_e)=L_{\text{av}}\mathbf{I}+L_\Delta\begin{bmatrix}\cos2\theta_e&\sin2\theta_e\\\sin2\theta_e&-\cos2\theta_e\end{bmatrix},\qquad L_{\text{av}}=\frac{L_d+L_q}{2},\;\;L_\Delta=\frac{L_d-L_q}{2}. \tag{1.5}
$$

Sprawdzenie: podstawiam $\mathbf{L}_{dq}=\mathrm{diag}(L_d,L_q)$ i obliczam $\mathbf{R}^T\mathbf{L}_{dq}\mathbf{R}$. Otrzymuję dokładnie macierz (1.5), gdy $\mathbf{L}_{\alpha\beta}=\mathbf{R}^T\mathbf{L}_{dq}\mathbf{R}$. Zatem (1.5) jest równoważna diagonalnej macierzy w osiach dq. Parametry $L_{\text{av}}$ i $L_\Delta$ są wyznaczalne z pomiarów indukcyjności w funkcji położenia wirnika (sekcja 11.2) [T].

**SPMSM.** Magnesy znajdują się na powierzchni wirnika; szczelina jest niemal jednorodna. Reluktancja wzdłuż d i q jest taka sama, zatem $L_d=L_q=L_s$ (w przybliżeniu, z pominięciem efektu zębów). Moment:

$$
T_e=\frac32 p\,\psi_f\,i_q. \tag{1.6}
$$

**IPMSM.** Magnesy są zagłębione w rdzeniu wirnika. Oś d przechodzi przez magnes o przenikalności zbliżonej do powietrza, więc reluktancja jest duża i $L_d$ jest mała. Oś q przechodzi przez żelazo, więc $L_q>L_d$ (najczęściej). Stosunek $\xi=L_q/L_d>1$ opisuje saliencję. Ta różnica daje dodatkowy moment reluktancyjny i zmienia strategię optymalnego sterowania (MTPA, osłabianie strumienia) [T, Morimoto i in., 1994; Krause i in., 2013].

**Uwaga o nasyceniu [U].** $L_d$ i $L_q$ zależą od prądów (głównie od $i_d$ przez nasycenie od strumienia magnesów i prądu osi d). Model z parametrami stałymi jest przybliżeniem. Wpływ tego uproszczenia ocenia się w sekcji 9.4.

### 1.4 Moment elektromagnetyczny

Moment wyprowadzam z bilansu mocy. Moc chwilowa pobierana z sieci (przy transformacji niezmienniczej amplitudowo):

$$
P_{el}=\frac32\left(v_d i_d+v_q i_q\right).
$$

Podstawiając (1.3):

$$
P_{el}=\frac32\Big[R_s(i_d^2+i_q^2)+i_d\frac{d\lambda_d}{dt}+i_q\frac{d\lambda_q}{dt}+\omega_e(i_q\lambda_d-i_d\lambda_q)\Big].
$$

Pierwszy człon to straty omowe. Drugi to pochodna energii magnetycznej (dla liniowego modelu z $\psi_f$ stałym: $i_d\,d\lambda_d/dt+i_q\,d\lambda_q/dt=\frac{d}{dt}\big(\tfrac12L_di_d^2+\tfrac12L_qi_q^2\big)$). Trzeci człon to moc przekazywana do wirnika:

$$
P_{gap}=\frac32\omega_e\,(i_q\lambda_d-i_d\lambda_q)=\frac32\omega_e\big[\psi_f i_q+(L_d-L_q)i_di_q\big].
$$

Moment: $T_e=P_{gap}/\omega_m$, a $\omega_e/\omega_m=p$:

$$
\boxed{\;T_e=\frac32 p\big[\psi_f i_q+(L_d-L_q)\,i_d i_q\big]\;} \tag{1.7}
$$

Pierwszy człon to moment magnesowy (wzbudzenie), drugi to moment reluktancyjny. Dla SPMSM drugi człon znika [T].

### 1.5 Równanie mechaniczne

Dynamika wirnika (bilans momentów):

$$
J\frac{d\omega_m}{dt}=T_e-T_L-B\,\omega_m,\qquad \frac{d\theta_m}{dt}=\omega_m. \tag{1.8}
$$

Tarcie Coulomba i moment zależny od prędkości są pominięte. W razie potrzeby dodaje się człon $-T_c\,\mathrm{sgn}(\omega_m)$ [U]. Równanie (1.8) z (1.7) daje:

$$
\frac{d\omega_m}{dt}=\frac{1}{J}\Big[\tfrac32p\big(\psi_f i_q+(L_d-L_q)i_di_q\big)-T_L-B\omega_m\Big]. \tag{1.9}
$$

Równanie (1.9) jest nieliniowe, bo zawiera iloczyn $i_di_q$. Mechaniczna stała czasowa $\tau_m=J/B$ jest zwykle o rząd lub dwa większa niż elektryczna $\tau_e=L/R_s$. Ta różnica skal czasowych ma kluczowe znaczenie dla projektu w sekcji 8 [T/U].

### 1.6 Ograniczenia modelu [U]

Model pomija: harmoniczne SEM, nasycenie, straty w żelazie, opóźnienia i martwy czas falownika, zależność $R_s$ od temperatury, zjawiska w szczelinie. Każde z nich wpływa na jakość predykcji, co analizuję w sekcjach 9 i 11.

---

## 2. Reprezentacje modelu PMSM

### 2.1 Postać równań różniczkowych

Z (1.3) i (1.4), przy $\lambda_d=L_di_d+\psi_f$ i $\lambda_q=L_qi_q$:

$$
\begin{aligned}
\frac{di_d}{dt}&=-\frac{R_s}{L_d}i_d+\frac{L_q}{L_d}\omega_e\,i_q+\frac{1}{L_d}v_d,\\[4pt]
\frac{di_q}{dt}&=-\frac{R_s}{L_q}i_q-\frac{L_d}{L_q}\omega_e\,i_d-\frac{\psi_f}{L_q}\omega_e+\frac{1}{L_q}v_q.
\end{aligned} \tag{2.1}
$$

Każde równanie zawiera: człon dyssypacyjny (strata omowa), człon sprzężenia krzyżowego i człon napięcia sterującego. Człon $-\psi_f\omega_e/L_q$ to back-EMF w osi q, który jest zakłóceniem znanym (przy zmierzonym $\omega_e$).

### 2.2 Model przestrzeni stanów

**(a) Model elektryczny: $\mathbf{x}=[i_d,i_q]^T$.** Zapisuję w postaci:

$$
\dot{\mathbf{x}}=\mathbf{A}(\omega_e)\mathbf{x}+\mathbf{B}\mathbf{u}+\mathbf{E}(\omega_e),\qquad \mathbf{u}=[v_d,v_q]^T, \tag{2.2}
$$

$$
\mathbf{A}(\omega_e)=\begin{bmatrix}-\dfrac{R_s}{L_d}&\dfrac{L_q}{L_d}\omega_e\\[6pt]-\dfrac{L_d}{L_q}\omega_e&-\dfrac{R_s}{L_q}\end{bmatrix},\quad
\mathbf{B}=\begin{bmatrix}\dfrac1{L_d}&0\\0&\dfrac1{L_q}\end{bmatrix},\quad
\mathbf{E}(\omega_e)=\begin{bmatrix}0\\-\dfrac{\psi_f}{L_q}\omega_e\end{bmatrix}.
$$

Macierz $\mathbf{A}$ zależy od prędkości, więc model jest liniowy w zmiennych stanu, ale zmienny w czasie (LTV) i z parametrem $\omega_e$ [T].

**Właściwości $\mathbf{A}$.** Wartości własne wyznaczam ze wzoru $\lambda^2-\tau\lambda+\det\mathbf{A}=0$, gdzie $\tau=\mathrm{tr}\,\mathbf{A}$. Otrzymuję:

$$
\lambda_{1,2}=-\frac{R_s}{2}\Big(\frac1{L_d}+\frac1{L_q}\Big)\pm\sqrt{\Big(\frac{R_s}{2}\Big)^2\Big(\frac1{L_d}-\frac1{L_q}\Big)^2-\omega_e^2}. \tag{2.3}
$$

Dla SPMSM ($L_d=L_q=L_s$) mamy $\lambda_{1,2}=-R_s/L_s\pm j\omega_e$. Część rzeczywista to tłumienie elektryczne, a część urojona to częstotliwość wirowania prądów. Wzór (2.3) pokazuje, że przy dużej prędkości w IPMSM pierwiastek może być urojony i sprzężenia dominują nad dyssypacją [T].

**(b) Model elektromechaniczny: $\mathbf{x}=[i_d,i_q,\omega_m]^T$.** Dodaję równanie (1.9). Ponieważ $\omega_e=p\omega_m$, równania (2.1) zawierają iloczyn $\omega_m i_q$ i $\omega_m$ jako zmienną stanu. Model staje się **bilinearny**:

$$
\dot{\mathbf{x}}=\mathbf{f}(\mathbf{x},\mathbf{u},T_L)=\begin{bmatrix}-\frac{R_s}{L_d}i_d+p\frac{L_q}{L_d}\omega_m i_q+\frac{v_d}{L_d}\\[4pt]-\frac{R_s}{L_q}i_q-p\frac{L_d}{L_q}\omega_m i_d-p\frac{\psi_f}{L_q}\omega_m+\frac{v_q}{L_q}\\[4pt]\frac1J\Big[\frac32p\big(\psi_f i_q+(L_d-L_q)i_di_q\big)-T_L-B\omega_m\Big]\end{bmatrix}. \tag{2.4}
$$

Obecność iloczynów $\omega_m i_q$, $\omega_m i_d$, $i_d i_q$ oznacza, że model nie jest liniowy. Do predykcji w MPC należy go linearyzować lub zamrażać część zmiennych (sekcja 8.2) [T].

**(c) Model rozszerzony o położenie.** Dodaję $\dot\theta_e=p\omega_m$ jako czwartą zmienną. Jest to konieczne, gdy $\theta_e$ wpływa na predykcję (przekształcenie dq↔αβ, ograniczenia sześciokątne z sekcji 6). Położenie nie wpływa na dynamikę prądów poza transformacją, więc w modelu prądowym jest parametrem, a nie zmienną predykcyjną [T].

### 2.3 Postać macierzowa

Ogólna postać liniowa z zależnością od parametru:

$$
\dot{\mathbf{x}}=\mathbf{A}(\mathbf{p}(t))\mathbf{x}+\mathbf{B}\mathbf{u}+\mathbf{E}(\mathbf{p}(t))\qquad\text{(LPV, } \mathbf{p}=\omega_e\text{)}.
$$

Przy zamrożeniu $\omega_e$ w przedziale próbkowania model jest LTI.

### 2.4 Postać dyskretna

Podrozdział opisuje zasadę; pełne wyprowadzenia dla różnych schematów są w sekcji 9. Dla stałego $\omega_e$ w przedziale $[kT_s,(k+1)T_s)$ i stałego $\mathbf{u}$:

$$
\mathbf{x}_{k+1}=\mathbf{\Phi}\mathbf{x}_k+\mathbf{\Gamma}\mathbf{u}_k+\mathbf{\Psi}. \tag{2.5}
$$

### 2.5 Zalety i ograniczenia reprezentacji w kontekście MPC

| Reprezentacja | Zalety | Ograniczenia |
|---|---|---|
| (a) $[i_d,i_q]$ | mały wymiar (2×2), szybka predykcja, dobra zgodność z dynamiką prądową, model dobrze określony | wymaga znajomości $\omega_e$ i $\psi_f$ jako parametrów; brak dynamiki prędkości |
| (b) $[i_d,i_q,\omega_m]$ | uwzględnia dynamikę mechaniczną, pozwala optymalizować prędkość bezpośrednio | nieliniowość bilinearna; wolna dynamika mechaniczna sprawia, że w krótkim horyzoncie predykcja prędkości jest prawie stała |
| (c) rozszerzony o $\theta_e$ | niezbędny dla ograniczeń w sześciokącie i dla dokładnej predykcji napięć fazowych | zwiększa wymiar i liczbę operacji trygonometrycznych |

---

## 3. Warianty CCS-MPC dla PMSM

### 3.1 Idea CCS-MPC i różnica względem FCS-MPC

**Continuous Control Set MPC (CCS-MPC)** wyznacza sterowanie $\mathbf{u}_k\in\mathcal{U}\subset\mathbb{R}^m$ jako rozwiązanie problemu optymalizacji na zbiorze ciągłym (typowo wielościan lub kula). Sygnał podawany do modulatora jest wielkością ciągłą, a modulacja (np. SVPWM) realizuje go z ograniczonym błędem [T].

**Finite Control Set MPC (FCS-MPC)** wybiera sterowanie z dyskretnego zbioru dopuszczalnych stanów łączników (dla falownika trójfazowego $2^3=8$ wektorów, łącznie z zerowymi). Predykcja i kryterium są obliczane dla każdego wektora, a wybór to przeszukanie skończonego zbioru [T, Kouro i in., 2009; Rodríguez i in., 2013].

| Cecha | CCS-MPC | FCS-MPC |
|---|---|---|
| Zbiór sterowań | ciągły (wielościan / kula) | skończony (8 stanów łączników) |
| Częstotliwość przełączeń | stała (dzięki modulatorowi) | zmienna, zależy od wyboru |
| Optymalizacja | QP lub rozwiązanie analityczne | przeszukanie (enumeracja) |
| Ograniczenia | jawne, w modelu optymalizacji | pośrednie lub przez wykluczenie wektorów |
| Liczba wag | zwykle mniejsza | zwykle wagi kosztu składowych (np. $\lambda_\text{flux}$) |
| Złożoność obliczeniowa | rośnie z liczbą zmiennych decyzyjnych | prosta na wektor, ale wiele predykcji |

**Dlaczego CCS-MPC w napędzie?** Stała częstotliwość przełączeń ułatwia projekt filtrów i EMC oraz daje przewidywalne pasmo prądowe. CCS-MPC pozwala także wprost użyć modulatora i znanych własności SVPWM [P].

### 3.2 Taksonomia wariantów

Warianty nie są rozłącznymi klasami. Można je opisać czterema niezależnymi decyzjami:

1. **Horyzont**: jednokrokowy ($N=1$) lub wielokrokowy ($N>1$).
2. **Ograniczenia**: brak lub jawne (w QP).
3. **Struktura sterowania**: samo prądy, prądy + prędkość w pętli wewnętrznej, czy prędkość przez zewnętrzny PI.
4. **Model**: liniowy (zamrożony $\omega_e$) czy nieliniowy/bilinearny (z $\omega_m$ jako stanem).

Przykładowo „jednokrokowe MPC z ograniczeniami" jest możliwe tylko w ramach QP z $N=1$, a „MPC z regulacją prędkości" może działać z modelem liniowym (zewnętrzny PI) lub bilinearnym (zintegrowanym).

### 3.3 Opis wariantów

Dla każdego wariantu podaję: model, predykcję, kryterium, zmienne decyzyjne, sposób wyznaczenia sterowania, zalety, ograniczenia i wymagania obliczeniowe. Szczegóły matematyczne są w sekcjach 5–8.

**W1: Jednokrokowe MPC bez ograniczeń (analityczne).**
- *Model*: (2.5) z $\mathbf{x}=[i_d,i_q]^T$, z opóźnieniem jednego okresu (sekcja 9.2).
- *Predykcja*: $\mathbf{x}_{k+2}=\mathbf{\Phi}\hat{\mathbf{x}}_{k+1}+\mathbf{\Gamma}\mathbf{u}_k+\mathbf{\Psi}$.
- *Kryterium*: $J=(\mathbf{r}-\mathbf{x}_{k+2})^T\mathbf{Q}(\mathbf{r}-\mathbf{x}_{k+2})+\mathbf{u}_k^T\mathbf{W}\mathbf{u}_k$.
- *Zmienne decyzyjne*: $\mathbf{u}_k\in\mathbb{R}^2$.
- *Rozwiązanie*: zamknięte (wzór (7.5)).
- *Zalety*: najmniejszy koszt obliczeń, brak iteracji, analityczna interpretacja, łatwa implementacja.
- *Ograniczenia*: brak jawnych ograniczeń (napięcie może wyjść poza sześciokąt), brak optymalności w horyzoncie wielokrokowym.
- *Wymagania*: kilkadziesiąt operacji zmiennoprzecinkowych na krok.

**W2: Jednokrokowe MPC z karą za zmiany sterowania (Δu).**
- Jak W1, z dodatkowym członem $(\mathbf{u}_k-\mathbf{u}_{k-1})^T\mathbf{W}_\Delta(\mathbf{u}_k-\mathbf{u}_{k-1})$.
- *Rozwiązanie*: zamknięte, z członem $\mathbf{W}_\Delta\mathbf{u}_{k-1}$.
- *Zalety*: wygładza sterowanie, ogranicza skoki napięcia, zmniejsza wrażliwość na szum pomiarowy.
- *Ograniczenia*: kompromis tłumienia i szybkości (zależy od $\mathbf{W}_\Delta$).

**W3: Wielokrokowe MPC bez jawnych ograniczeń (N-krokowe, LQ).**
- *Model*: (2.5), przy $\omega_e$ zamrożonym lub ekstrapolowanym na horyzont.
- *Predykcja*: macierze $\mathfrak{F}, \mathfrak{G}, \mathfrak{h}$ (sekcja 5.3).
- *Kryterium*: $J=\sum_{i}(\mathbf{r}-\mathbf{x}_{k+i})^T\mathbf{Q}(\cdot)+\sum_j \mathbf{u}^T\mathbf{W}\mathbf{u}$.
- *Rozwiązanie*: $\mathbf{U}^*=(\mathfrak{G}^T\bar{\mathbf{Q}}\mathfrak{G}+\bar{\mathbf{W}})^{-1}\mathfrak{G}^T\bar{\mathbf{Q}}(\cdot)$, tj. liniowa funkcja stanu i referencji.
- *Zalety*: pozwala na predykcję w horyzoncie, wykorzystuje znane przyszłe referencje (preview); bez QP.
- *Ograniczenia*: jak W1 w zakresie ograniczeń; przy $\omega_e$ zmiennym wymaga przeliczania $\mathfrak{G}$.
- *Wymagania*: inwersja macierzy $2N_c\times2N_c$ (dla $N_c\le 3$ wykonalna, ale na STM32 zwykle lepiej rozwiązać układ liniowy niż odwracać macierz).

**W4: Wielokrokowe MPC z pełnymi ograniczeniami (QP).**
- *Ograniczenia*: sześciokąt napięciowy (sekcja 6.2), ograniczenia prądowe (miękkie), ograniczenia zmian napięcia.
- *Rozwiązanie*: QP w każdym kroku (aktywny zbiór, metoda punktu wewnętrznego, ADMM/OSQP, qpOASES) [Ferreau i in., 2014; Stellato i in., 2020].
- *Zalety*: systematyczna obsługa ograniczeń, konieczna do osłabiania strumienia i ograniczania prądu.
- *Ograniczenia*: złożoność czasowa zmienna (trudna do uwiarygodnienia dla pracy w czasie rzeczywistym), wymaga zapewnienia czasu maksymalnego.
- *Wymagania*: wymiar QP $2N_c$ zmiennych, $6N_c$ ograniczeń napięciowych plus prądowe.

**W5: CCS-MPC prądowy z zewnętrznym PI prędkości.**
- Pętla zewnętrzna: PI prędkości → $i_q^*$ (i $i_d^*$ z MTPA/FW). Pętla wewnętrzna: W1–W4.
- *Zalety*: prosta i sprawdzona struktura przemysłowa, łatwa integracja z obecnym FOC.
- *Ograniczenia*: brak optymalizacji wspólnej, zależność od strojenia PI, wymaga ograniczeń $i_q^*$.

**W6: Zintegrowany CCS-MPC (prądy + prędkość).**
- Model (2.4), funkcja kosztu z błędem prędkości i prądów, optymalizacja napięć.
- *Zalety*: formalnie najpełniejszy. Pozwala na predykcję prędkości i uwzględnienie $T_L$.
- *Ograniczenia*: nieliniowość, wolna dynamika mechaniczna sprawia, że krótki horyzont nie daje sygnału do sterowania prędkością; długi horyzont jest kosztowny (sekcja 8.2).

**W7: Wariant hybrydowy wielokrotnej częstotliwości.**
- Zewnętrzny MPC prędkości z modelem mechanicznym przy niższej częstotliwości (np. 1–2 kHz, horyzont rzędu dziesiątek ms) wyznacza $i_q^*$; wewnętrzny W1–W4 działa z $f_s$ = 10–20 kHz.
- *Zalety*: wykorzystuje zalety MPC w obu skalach czasowych przy akceptowalnym koszcie obliczeń.
- *Ograniczenia*: złożoność implementacji i strojenia dwóch pętli MPC.

**Mapowanie na wymagania zadania.** „Pełna optymalizacja z ograniczeniami" = W4; „bez jawnych ograniczeń" = W3; „jednokrokowe" = W1, W2; „dłuższy horyzont" = W3, W4; „regulacja prądów" = W1–W4; „prądy i prędkość" = W6, W7; „nadrzędny PI prędkości" = W5.

---

## 4. Teoria Model Predictive Control

### 4.1 Ogólne sformułowanie problemu

Rozważam układ dyskretny $\mathbf{x}_{k+1}=f(\mathbf{x}_k,\mathbf{u}_k)$ z ograniczeniami $\mathbf{x}_k\in\mathcal{X}$, $\mathbf{u}_k\in\mathcal{U}$. W chwili $k$ wyznaczam sekwencję sterowań $\mathbf{U}_k=\{\mathbf{u}_{k|k},\dots,\mathbf{u}_{k+N-1|k}\}$ minimalizującą

$$
J_k(\mathbf{x}_k,\mathbf{U}_k)=\sum_{i=0}^{N-1}\ell(\mathbf{x}_{k+i|k},\mathbf{u}_{k+i|k})+V_f(\mathbf{x}_{k+N|k}), \tag{4.1}
$$

przy $\mathbf{x}_{k+i+1|k}=f(\mathbf{x}_{k+i|k},\mathbf{u}_{k+i|k})$, $\mathbf{x}_{k|k}=\mathbf{x}_k$, $\mathbf{x}_{k+i|k}\in\mathcal{X}$, $\mathbf{u}_{k+i|k}\in\mathcal{U}$. Notacja $(\cdot)_{k+i|k}$ oznacza wartość przewidywaną dla chwili $k+i$ obliczoną w chwili $k$ [T, Camacho i Bordons, 2007; Rawlings i in., 2017].

Stosuję pierwszy element optymalnej sekwencji, $\mathbf{u}_k=\mathbf{u}^*_{k|k}$, a w następnym kroku powtarzam optymalizację z nowym pomiarem. Jest to **zasada przesuwającego się horyzontu** (receding horizon). Wynikiem jest prawo sterowania w postaci sprzężenia zwrotnego $\mathbf{u}_k=\kappa_N(\mathbf{x}_k)$, zdefiniowanego niejawnie przez rozwiązanie problemu [T].

### 4.2 Zasada optymalności Bellmana

Dla $N$ kroków funkcja wartości $V_j(\mathbf{x})$ spełnia rekurencję:

$$
V_N(\mathbf{x})=V_f(\mathbf{x}),\qquad V_j(\mathbf{x})=\min_{\mathbf{u}\in\mathcal{U}}\big[\ell(\mathbf{x},\mathbf{u})+V_{j+1}(f(\mathbf{x},\mathbf{u}))\big].
$$

Ta rekurencja (programowanie dynamiczne) jest punktem wyjścia dla wyprowadzenia równania Riccatiego w sekcji 4.5 i dla dyskretnej wersji wariantu W3 [T].

### 4.3 Stabilność (założenia i ich rola)

Dla ograniczonego MPC stabilność zamkniętego układu uzyskuje się zwykle przez:
- koszt terminalny $V_f$ będący funkcją Lapunowa dla regulatora lokalnego,
- zbiór terminalny $\mathcal{X}_f$ niezmienniczy dla tego regulatora,
- spełnienie warunku zmniejszania kosztu (monotoniczność funkcji wartości) [T, Mayne i in., 2000].

W sterowaniu prądami PMSM stabilność dynamiki prądowej przy stałych parametrach wynika z dodatniości stałych czasu $L/R$, a predykcja nie wprowadza niestabilności, o ile horyzont jest krótki i model dobrze odpowiada obiektowi. Formalny dowód stabilności wymaga jednak uwzględnienia opóźnień, błędów parametrów i ograniczeń. **Uwaga [U]:** w praktyce często pomija się koszt terminalny i zbiór terminalny, zastępując je dużym $N$ lub wagą końcową. Zakres tego uproszczenia należy zaznaczyć w pracy magisterskiej.

### 4.4 Problem kwadratowy (QP)

Dla liniowego modelu i kosztu kwadratowego z liniowymi ograniczeniami problem (4.1) sprowadza się do QP. Sekcja 5.3 pokazuje konstrukcję macierzy. Ogólna postać:

$$
\min_{\mathbf{z}}\;\tfrac12\mathbf{z}^T\mathbf{H}\mathbf{z}+\mathbf{f}^T\mathbf{z}\quad\text{p.w.}\quad\mathbf{G}\mathbf{z}\le\mathbf{w}. \tag{4.2}
$$

Ponieważ $\mathbf{H}\succ0$ (przy $\mathbf{W}\succ0$), problem jest wypukły. Warunki KKT są wtedy warunkami koniecznymi i wystarczającymi optymalności [T, Boyd i Vandenberghe, 2004]. Dla małych problemów dobrze działają metody aktywnego zbioru (qpOASES), dla większych metody punktu wewnętrznego lub ADMM (OSQP).

### 4.5 Zasada maksimum Pontriagina (PMP)

**Kiedy jest właściwa.** PMP jest sformułowaniem ciągłym. Stosuję ją do wyjaśnienia struktury optymalnego sterowania i do analizy wariantu bez ograniczeń. W praktyce implementuje się dyskretny problem (4.2) [T, Pontryagin i in., 1962; Kirk, 1970].

**Problem ciągły.**

$$
\min_{\mathbf{u}(\cdot)}\;\mathcal{J}=\int_{t_0}^{t_f}\underbrace{\big[(\mathbf{x}-\mathbf{x}_r)^T\mathbf{Q}(\mathbf{x}-\mathbf{x}_r)+\mathbf{u}^T\mathbf{W}\mathbf{u}\big]}_{\ell}\,dt+(\mathbf{x}(t_f)-\mathbf{x}_r)^T\mathbf{Q}_f(\mathbf{x}(t_f)-\mathbf{x}_r),
$$

$$
\dot{\mathbf{x}}=\mathbf{A}\mathbf{x}+\mathbf{B}\mathbf{u}+\mathbf{E},\qquad \mathbf{u}(t)\in\mathcal{U}.
$$

**Funkcja Hamiltona.** Z mnożnikami (kostanem) $\boldsymbol\lambda$:

$$
H(\mathbf{x},\mathbf{u},\boldsymbol\lambda)=\ell(\mathbf{x},\mathbf{u})+\boldsymbol\lambda^T(\mathbf{A}\mathbf{x}+\mathbf{B}\mathbf{u}+\mathbf{E}).
$$

**Równania stanu i sprzężone.**

$$
\dot{\mathbf{x}}=\frac{\partial H}{\partial\boldsymbol\lambda},\qquad \dot{\boldsymbol\lambda}=-\frac{\partial H}{\partial\mathbf{x}}=-2\mathbf{Q}(\mathbf{x}-\mathbf{x}_r)-\mathbf{A}^T\boldsymbol\lambda,\qquad \boldsymbol\lambda(t_f)=2\mathbf{Q}_f(\mathbf{x}(t_f)-\mathbf{x}_r).
$$

**Warunek optymalności.** Minimalizacja $H$ względem $\mathbf{u}$ na zbiorze $\mathcal{U}$:

$$
\mathbf{u}^*=\arg\min_{\mathbf{u}\in\mathcal{U}}H(\mathbf{x}^*,\mathbf{u},\boldsymbol\lambda^*).
$$

**Przypadek bez ograniczeń.** Z $\partial H/\partial\mathbf{u}=2\mathbf{W}\mathbf{u}+\mathbf{B}^T\boldsymbol\lambda=0$:

$$
\mathbf{u}^*=-\tfrac12\mathbf{W}^{-1}\mathbf{B}^T\boldsymbol\lambda. \tag{4.3}
$$

**Przypadek z ograniczeniami.** Dla $\mathbf{W}\succ0$ minimalizacja $H$ po $\mathbf{u}$ jest równoważna rzutowi $\mathbf{u}_0=-\tfrac12\mathbf{W}^{-1}\mathbf{B}^T\boldsymbol\lambda$ na $\mathcal{U}$ w metryce $\mathbf{W}$. Dla ograniczeń kostkowych (osobno dla każdej składowej, $\mathbf{W}$ diagonalne) jest to nasycenie. Dla kuli $\|\mathbf{u}\|\le U_{\max}$ i $\mathbf{W}=w\mathbf{I}$ jest to skalowanie radialne.

**Równanie Riccatiego.** Dla $\mathbf{E}=0$, $\mathbf{x}_r=0$ przyjmuję $\boldsymbol\lambda=2\boldsymbol\Pi(t)\mathbf{x}$. Wtedy $\dot{\mathbf{x}}=(\mathbf{A}-\mathbf{B}\mathbf{W}^{-1}\mathbf{B}^T\boldsymbol\Pi)\mathbf{x}$ i z różniczkowania:

$$
\dot{\boldsymbol\Pi}+\boldsymbol\Pi\mathbf{A}+\mathbf{A}^T\boldsymbol\Pi-\boldsymbol\Pi\mathbf{B}\mathbf{W}^{-1}\mathbf{B}^T\boldsymbol\Pi+\mathbf{Q}=0,\qquad \boldsymbol\Pi(t_f)=\mathbf{Q}_f.
$$

Dla $t_f\to\infty$ otrzymujemy równanie algebraiczne Riccatiego i stałe prawo $\mathbf{u}^*=-\mathbf{K}\mathbf{x}$, $\mathbf{K}=\mathbf{W}^{-1}\mathbf{B}^T\boldsymbol\Pi$ [T].

**Interpretacja dla PMSM.** Równanie sprzężone $\dot{\boldsymbol\lambda}=-2\mathbf{Q}(\mathbf{x}-\mathbf{x}_r)-\mathbf{A}^T\boldsymbol\lambda$ rozwiązywane wstecz w czasie pokazuje, że $\boldsymbol\lambda(t)$ zależy od przyszłych odchyleń prądu od referencji. Zatem optymalne napięcie (4.3) w chwili $t$ zależy od przewidywanych przyszłych błędów. Jest to formalne uzasadnienie korzyści wynikających z podglądu referencji (preview) [T]. W PI takiego podglądu nie ma.

**Dlaczego nie PMP w implementacji?** Rozwiązanie wymaga dwupunktowego zagadnienia brzegowego (TPBVP), które nie jest realizowalne w czasie rzeczywistym przy $f_s=10\text{–}20$ kHz. Dla kwadratowego kosztu i liniowego modelu przechodzimy do dyskretnego problemu (4.2) i otrzymujemy te same wyniki, co dyskretne równanie Riccatiego (dla bez ograniczeń) lub QP (dla ograniczeń).

### 4.6 Kiedy stosować PMP, a kiedy QP lub metody numeryczne

| Sytuacja | Zalecane podejście |
|---|---|
| Analiza struktury optymalnego sterowania, interpretacja, dowody | PMP |
| Problem bez ograniczeń, liniowy, kwadratowy | Riccati (ciągły/dyskretny), równoważnie wzór (5.5) |
| Problem z ograniczeniami liniowymi (sześciokąt, kula prądowa jako wielokąt) | QP (aktywny zbiór, punkt wewnętrzny) |
| Problem nieliniowy (bilinearny model z $\omega_m$) | SQP lub linearyzacja iteracyjna, albo zamrożenie zmiennych |
| Wymagania czasu rzeczywistego, mały wymiar | QP o stałej liczbie iteracji lub rozwiązanie analityczne z rzutem |

---

## 5. Przejście od ogólnego MPC do sterowania prądami PMSM

To rdzeń opracowania. Każdy krok wynika z poprzedniego.

### Krok 1. Wybór wektora stanu i sterowania

- Stan: $\mathbf{x}_k=[i_{d,k},i_{q,k}]^T$ (zmierzony lub estymowany).
- Sterowanie: $\mathbf{u}_k=[v_{d,k},v_{q,k}]^T$ (napięcia dq).
- Parametry zmienne w czasie: $\omega_{e,k}$ (zmierzony/estymowany), $\theta_{e,k}$ (potrzebne do ograniczeń i transformacji), $\psi_f$, $L_d$, $L_q$, $R_s$ (znane z identyfikacji).
- Zakłócenia: $T_L$ nie wchodzi do modelu prądowego. Ewentualna niezgodność parametrów jest modelowana przez stan zakłócenia (sekcja 9.4) [P].

**Uzasadnienie wyboru** [P]: napięcia dq są bezpośrednio związane z prądami przez model (2.2), a jedyny dodatkowy człon to back-EMF. Wybór wektora napięć dq zamiast napięć fazowych zmniejsza wymiar problemu z 3 do 2 (wektor zerowy jest niezależny przy braku przewodu zerowego).

### Krok 2. Dyskretyzacja modelu

Przyjmuję zero-order hold (ZOH) z napięciem stałym w okresie $T_s$ i $\omega_e$ stałym w przedziale. Wtedy (wyprowadzenie w sekcji 9.1):

$$
\mathbf{x}_{k+1}=\mathbf{\Phi}\mathbf{x}_k+\mathbf{\Gamma}\mathbf{u}_k+\mathbf{\Psi},\qquad
\mathbf{\Phi}=e^{\mathbf{A}T_s},\quad \mathbf{\Gamma}=\Big(\int_0^{T_s}e^{\mathbf{A}\sigma}d\sigma\Big)\mathbf{B},\quad \mathbf{\Psi}=\Big(\int_0^{T_s}e^{\mathbf{A}\sigma}d\sigma\Big)\mathbf{E}. \tag{5.1}
$$

Uwzględniam opóźnienie jednego okresu. Napięcie $\mathbf{u}_k$ obliczone w chwili $k$ jest przykładane w przedziale $[(k+1)T_s,(k+2)T_s)$. Predykcja wymaga więc:

$$
\hat{\mathbf{x}}_{k+1}=\mathbf{\Phi}\mathbf{x}_k+\mathbf{\Gamma}\mathbf{u}_{k-1}+\mathbf{\Psi},\qquad \mathbf{x}_{k+i+1}=\mathbf{\Phi}\mathbf{x}_{k+i}+\mathbf{\Gamma}\mathbf{u}_{k+i-1}+\mathbf{\Psi},\;\;i\ge1. \tag{5.2}
$$

Sterowanie $\mathbf{u}_{k-1}$ jest już znane (obliczone w poprzednim kroku), więc $\hat{\mathbf{x}}_{k+1}$ jest znane w chwili $k$ [T]. Ta konstrukcja jest standardem kompensacji opóźnienia w predykcyjnym sterowaniu [Rodríguez i Cortés, 2012].

### Krok 3. Predykcja prądów

Dla horyzontu $N$ (decyzje $\mathbf{u}_k,\dots,\mathbf{u}_{k+N-1}$, przewidywane stany $\mathbf{x}_{k+2},\dots,\mathbf{x}_{k+N+1}$) stosuję zapis macierzowy. Oznaczmy $\mathbf{X}=[\mathbf{x}_{k+2}^T,\dots,\mathbf{x}_{k+N+1}^T]^T$, $\mathbf{U}=[\mathbf{u}_k^T,\dots,\mathbf{u}_{k+N-1}^T]^T$. Wtedy:

$$
\mathbf{X}=\mathfrak{F}\hat{\mathbf{x}}_{k+1}+\mathfrak{G}\mathbf{U}+\mathfrak{h}, \tag{5.3}
$$

$$
\mathfrak{F}=\begin{bmatrix}\mathbf{\Phi}\\\mathbf{\Phi}^2\\\vdots\\\mathbf{\Phi}^N\end{bmatrix},\qquad
\mathfrak{G}=\begin{bmatrix}\mathbf{\Gamma}&\mathbf{0}&\cdots&\mathbf{0}\\\mathbf{\Phi}\mathbf{\Gamma}&\mathbf{\Gamma}&\cdots&\mathbf{0}\\\vdots&&\ddots&\vdots\\\mathbf{\Phi}^{N-1}\mathbf{\Gamma}&\cdots&\mathbf{\Phi}\mathbf{\Gamma}&\mathbf{\Gamma}\end{bmatrix},\qquad
\mathfrak{h}=\begin{bmatrix}\mathbf{\Phi}\mathbf{\Psi}+\mathbf{\Psi}\\\vdots\\\sum_{j=0}^{N-1}\mathbf{\Phi}^j\mathbf{\Psi}\end{bmatrix}.
$$

Uzasadnienie struktury: $\mathbf{x}_{k+i+1}=\mathbf{\Phi}\mathbf{x}_{k+i}+\mathbf{\Gamma}\mathbf{u}_{k+i-1}+\mathbf{\Psi}$, rozwinięcie rekurencji daje potęgi $\mathbf{\Phi}$ przy wkładach od sterowań z przeszłości horyzontu. Macierz $\mathfrak{G}$ jest dolnotrójkątna blokowo.

### Krok 4. Wartości zadane prądów

Referencja $\mathbf{r}=[i_d^*,i_q^*]^T$ jest wyznaczana poza MPC:
- **SPMSM**: $i_d^*=0$ (brak korzyści z $i_d\ne0$ przy braku saliencji i braku osłabiania), $i_q^*$ z pętli prędkości (W5) [T/P].
- **IPMSM**: $i_d^*$ z MTPA (sekcja 8.1) lub z osłabiania strumienia, zgodnie z ograniczeniem napięciowym (sekcja 6.3) [P].

Dla horyzontu wszystkie referencje są utrzymywane stałe (lub z prefiltrem), więc $\mathbf{R}_k=\mathbf{1}_N\otimes\mathbf{r}$ [P].

### Krok 5. Funkcja kosztu

Koszt kwadratowy z błędem prądów i kosztem sterowania:

$$
J_k=\sum_{i=2}^{N+1}(\mathbf{r}-\mathbf{x}_{k+i})^T\mathbf{Q}(\mathbf{r}-\mathbf{x}_{k+i})+\sum_{i=0}^{N-1}\mathbf{u}_{k+i}^T\mathbf{W}\mathbf{u}_{k+i}+\sum_{i=0}^{N-1}(\Delta\mathbf{u}_{k+i})^T\mathbf{W}_\Delta(\Delta\mathbf{u}_{k+i}). \tag{5.4}
$$

Wagi $\mathbf{Q}, \mathbf{W}, \mathbf{W}_\Delta\succeq0$ są decyzją projektową [P]. Ich skalowanie jest omówione w sekcji 6.1.

### Krok 6. Wyznaczenie optymalnego napięcia

**Przypadek jednokrokowy bez ograniczeń (zamknięte rozwiązanie).** Patrz sekcja 7, wzór (7.5).

**Przypadek wielokrokowy bez ograniczeń.** Stosując (5.3) do (5.4) i pomijając stałe, otrzymuję kwadratowy problem w $\mathbf{U}$. Wyprowadzenie: z $\mathbf{E}_0=\bar{\mathbf{R}}-\mathfrak{F}\hat{\mathbf{x}}_{k+1}-\mathfrak{h}$ mamy $J=(\mathbf{E}_0-\mathfrak{G}\mathbf{U})^T\bar{\mathbf{Q}}(\mathbf{E}_0-\mathfrak{G}\mathbf{U})+\mathbf{U}^T\bar{\mathbf{W}}\mathbf{U}$. Gradient zerowany:

$$
\mathbf{U}^*=\big(\mathfrak{G}^T\bar{\mathbf{Q}}\mathfrak{G}+\bar{\mathbf{W}}\big)^{-1}\mathfrak{G}^T\bar{\mathbf{Q}}\,\mathbf{E}_0. \tag{5.5}
$$

Stosuję tylko $\mathbf{u}_k=\mathbf{U}^*_{1:2}$ (pierwsze dwa elementy). Macierz do odwrócenia ma wymiar $2N\times2N$, co należy zoptymalizować obliczeniowo (sekcja 10.4).

**Przypadek z ograniczeniami.** Sekwencja $\mathbf{U}$ wynika z QP (4.2) z $\mathbf{H}=2(\mathfrak{G}^T\bar{\mathbf{Q}}\mathfrak{G}+\bar{\mathbf{W}})$, $\mathbf{f}=-2\mathfrak{G}^T\bar{\mathbf{Q}}\mathbf{E}_0$, ograniczenia z sekcji 6.2.

### Krok 7. Przekształcenie napięć dq na napięcia fazowe

$$
\mathbf{u}_{\alpha\beta}=\mathbf{R}^{-1}(\theta_e)\mathbf{u}_{dq}=\begin{bmatrix}\cos\theta_e&-\sin\theta_e\\\sin\theta_e&\cos\theta_e\end{bmatrix}\begin{bmatrix}v_d\\v_q\end{bmatrix},\qquad
\mathbf{v}_{abc}=\mathbf{T}_{\alpha\beta}^{-1}\mathbf{u}_{\alpha\beta}.
$$

Kąt $\theta_e$ powinien odpowiadać chwili, w której napięcie faktycznie działa (sekcja 9.3) [T/U].

### Krok 8. Generowanie PWM (SVPWM)

Wektor napięcia $\mathbf{u}_{\alpha\beta}=|V|e^{j\varphi}$ jest realizowany przez dwa sąsiednie wektory aktywne w sektorze o szerokości $\pi/3$ oraz wektory zerowe. Składowe wektora zapisuję w postaci:

$$
\mathbf{u}_{\alpha\beta}T_s=\tfrac{2V_{dc}}{3}\big(T_1 + T_2e^{j\pi/3}\big)\cdot\frac{1}{1}
$$

gdzie $\varphi\in[0,\pi/3)$ jest kątem względem początku sektora. Porównując części rzeczywiste i urojone (wyprowadzenie w sekcji 6.2):

$$
T_1=\frac{\sqrt3\,T_s|V|}{V_{dc}}\sin\!\Big(\frac\pi3-\varphi\Big),\qquad T_2=\frac{\sqrt3\,T_s|V|}{V_{dc}}\sin\varphi,\qquad T_0=T_s-T_1-T_2. \tag{5.6}
$$

Warunek $T_0\ge0$ jest równoważny $|V|\le V_{dc}/\sqrt3$ (sekcja 6.2). Czasy $T_1,T_2$ są przeliczane na czasy załączenia gałęzi i porównywane z licznikami PWM. Kolejność wektorów zerowych i symetria (centrum okresu) są decyzją projektową [P].

### Podejście A i B: porównanie

**Podejście A – CCS-MPC jako regulator prądów.** Zewnętrzny PI prędkości → $i_q^*$ (ograniczony) → CCS-MPC prądowy (W1–W4) → $\mathbf{u}_{dq}$ → SVPWM.

**Podejście B – zintegrowany CCS-MPC.** Model (2.4) z $\omega_m$ i $\theta_e$, predykcja $i_d,i_q,\omega_m$, koszt z błędami prądów i prędkości, wspólna optymalizacja napięć (W6).

| Kryterium | Podejście A | Podejście B |
|---|---|---|
| Stabilność | dobrze zbadana: PI prędkości + stabilny wewnętrzny MPC | trudniejsza analiza (nieliniowość bilinearna, zmienność $\omega$ w horyzoncie) |
| Dynamika prądowa | szybka (ograniczona przez opóźnienia i $f_s$) | jak w A, ale prędkość reaguje wolniej niż w PI z dobrze dobranymi zakresami |
| Jakość regulacji prędkości | zależy od strojenia PI i ograniczeń | teoretycznie lepsza (skoordynowana), praktycznie trudna do strojenia wag |
| Ograniczenia | jawne w pętli prądowej; prąd $i_q^*$ ograniczany w PI | jawne w całej optymalizacji |
| Złożoność obliczeniowa | niska/średnia | wysoka (większy horyzont do sensownej predykcji prędkości) |
| Łatwość implementacji | wysoka (struktura znana z FOC) | niska |

**Dlaczego A jest w praktyce preferowane?** Dynamika mechaniczna ma stałą czasową o rząd lub dwa większą niż elektryczna, więc w krótkim horyzoncie (kilka okresów $T_s$) prędkość zmienia się znikomo i sygnał sterowania ze strony prędkości jest bardzo słaby. Podejście B wymaga długiego horyzontu, co na STM32 przy 20 kHz jest nierealistyczne. PI w pętli zewnętrznej rozwiązuje ten problem przy niskim koszcie [P/T].

---

## 6. Funkcje kosztu i ograniczenia

### 6.1 Funkcje kosztu

**(a) Błąd prądów.** $J_i=\sum_i(\mathbf{r}-\mathbf{x}_{k+i})^T\mathbf{Q}(\mathbf{r}-\mathbf{x}_{k+i})$. Wagi $\mathbf{Q}=\mathrm{diag}(q_d,q_q)$ wybieram tak, by błędy były bezwymiarowe, np. $q_d=1/I_{\max}^2$, $q_q=1/I_{\max}^2$ (lub inaczej, jeśli $I_{d}$ i $I_q$ mają różne zakresy) [P].

**(b) Prędkość.** Dla W6: $J_\omega=w_\omega(\omega_m^*-\omega_{m,k+i})^2$. Waga $w_\omega$ musi kompensować różne skale (prędkość ~ 100–1000 rad/s, prąd ~ 1–10 A). Dobór wagi decyduje o balansie szybkości i zakresu prądu [P].

**(c) Regularyzacja sterowania.** $\mathbf{u}^T\mathbf{W}\mathbf{u}$ ogranicza amplitudę napięcia i wygładza sterowanie. Zbyt duże $\mathbf{W}$ spowalnia reakcję i może wprowadzić stały błąd przy szumie. Dla $\mathbf{W}\to0$ otrzymujemy deadbeat (sekcja 7.4) [T].

**(d) Zmiana sterowania.** $\Delta\mathbf{u}^T\mathbf{W}_\Delta\Delta\mathbf{u}$ ogranicza gradient napięcia. Ma sens przy szumie pomiarowym i dużych skokach $\omega$ [P].

**Wybór wag.** Dla bezwymiarowych błędów i sterowania waga równa $1/(\text{wartość graniczna})^2$ jest punktem startowym. Dalsze strojenie wymaga symulacji z modelem nieidealnym.

### 6.2 Ograniczenia napięciowe: wyprowadzenie obszaru osiągalnego

**Obszar napięć w osiach αβ.** Każda gałąź falownika ma dwa stany: $v_{x0}\in\{\pm V_{dc}/2\}$. Osiem kombinacji daje osiem wektorów napięciowych. Obliczam wektor napięć fazowych względem punktu gwiazdowego dla stanu $(1,0,0)$, tj. $v_{a0}=V_{dc}/2$, $v_{b0}=v_{c0}=-V_{dc}/2$. Wspólna składowa $v_{n0}=(v_{a0}+v_{b0}+v_{c0})/3=-V_{dc}/6$, więc:

$$
v_{an}=\tfrac{2V_{dc}}{3},\qquad v_{bn}=v_{cn}=-\tfrac{V_{dc}}{3}.
$$

Przy transformacji amplitudowo-niezmienniczej:

$$
\mathbf{v}_{\alpha\beta}=\tfrac23\big(v_{an}+\alpha v_{bn}+\alpha^2 v_{cn}\big)=\tfrac{2V_{dc}}{3},\qquad \alpha=e^{j2\pi/3}.
$$

Zatem wektor aktywny ma długość $2V_{dc}/3$ i kąt $0$. Analogicznie pozostałe pięć wektorów aktywnych leży w kątach $k\pi/3$, $k=1,\dots,5$, na okręgu o promieniu $2V_{dc}/3$. Sześć wektorów wyznacza sześciokąt foremny.

**Obszar osiągalny.** Konwencja: wektor napięcia w obszarze osiągalnym to kombinacja wypukła wektorów aktywnych i zerowych. Stąd obszar osiągalny (bez przemodulowania) jest wpisany w sześciokąt. Okrąg wpisany ma promień równy odległości od środka do krawędzi sześciokąta:

$$
r_{\text{okr}}=\frac{2V_{dc}}{3}\cos\frac\pi6=\frac{V_{dc}}{\sqrt3}.
$$

Zatem ograniczenie kołowe $|\mathbf{u}_{\alpha\beta}|\le V_{dc}/\sqrt3$ jest konserwatywnym przybliżeniem, a dokładnym obszarem SVPWM w zakresie liniowym jest sześciokąt [T, Holtz, 1994; Holmes i Lipo, 2003].

**Potwierdzenie z dwóch wektorów.** Dla $\varphi\in[0,\pi/3)$ z (5.6): $T_1+T_2=\frac{\sqrt3T_s|V|}{V_{dc}}\big(\sin(\pi/3-\varphi)+\sin\varphi\big)$. Maksimum sumy sinusów $\sin(\pi/3-\varphi)+\sin\varphi$ wynosi $1$ (dla $\varphi=\pi/6$). Warunek $T_1+T_2\le T_s$ daje $|V|\le V_{dc}/\sqrt3$ dla $\varphi=\pi/6$, a dla innych kątów granica jest wyższa, co odpowiada sześciokątowi. Stąd również wynika, że w kierunkach $0$ i $\pi/3$ granica sześciokąta jest dalsza ($2V_{dc}/3$) [T].

**Postać liniowa w osiach dq.** Krawędzie sześciokąta w osiach αβ mają normalne $\mathbf{n}_k=[\cos\varphi_k,\sin\varphi_k]^T$ z $\varphi_k=\pi/6+k\pi/3$, $k=0,\dots,5$, a ograniczenie to $\mathbf{u}_{\alpha\beta}\cdot\mathbf{n}_k\le V_{dc}/\sqrt3$. Wykorzystując $\mathbf{u}_{\alpha\beta}=\mathbf{R}^{-1}(\theta_e)\mathbf{u}_{dq}$:

$$
\mathbf{u}_{\alpha\beta}\cdot\mathbf{n}_k=v_d\cos(\varphi_k-\theta_e)+v_q\sin(\varphi_k-\theta_e).
$$

Zatem ograniczenia w dq:

$$
\boxed{\;v_d\cos(\varphi_k-\theta_e)+v_q\sin(\varphi_k-\theta_e)\le\frac{V_{dc}}{\sqrt3},\qquad k=0,\dots,5\;} \tag{6.1}
$$

Są to ograniczenia liniowe w $\mathbf{u}_{dq}$ z macierzą zależną od $\theta_e$ (przewidywanego w horyzoncie). Ten wynik jest wykorzystywany w QP (W4) [T].

**Wersja kołowa:** $v_d^2+v_q^2\le V_{dc}^2/3$ (nieliniowa, ale z rzutem analitycznym).

### 6.3 Ograniczenia prądowe i prędkościowe

**Prąd.** Ograniczenie termiczne i prądowe falownika:

$$
i_d^2+i_q^2\le I_{\max}^2.
$$

W predykcji wielokrokowej jest to ograniczenie na stanie, które wymaga miękkiego uwzględnienia (zmienna luzująca $\varepsilon\ge0$ z karą $\rho_\varepsilon\varepsilon^2$), aby QP pozostało wykonalne [P].

**Prędkość i ograniczenie napięciowe w stanie ustalonym.** Dla stanu ustalonego ($\dot{\mathbf{x}}=0$) i pominięciu $R_s$ z (2.1):

$$
v_d=-\omega_eL_qi_q,\qquad v_q=\omega_e(L_di_d+\psi_f).
$$

Wymóg $v_d^2+v_q^2\le V_{dc}^2/3$ daje:

$$
\omega_e^2\big[L_q^2i_q^2+(\psi_f+L_di_d)^2\big]\le\frac{V_{dc}^2}{3}. \tag{6.2}
$$

Dla danego $\omega_e$ jest to elipsa w płaszczyźnie $(i_d,i_q)$ o środku w $i_d=-\psi_f/L_d$ (**elipsa napięciowa**). Stąd wynikają dwie konsekwencje:
- przy braku $i_d<0$ prędkość maksymalna bez osłabienia to $\omega_{e,\max}\approx V_{dc}/(\sqrt3\psi_f)$ (dla $i=0$),
- $i_d<0$ zmniejsza wymagany strumień i przesuwa obszar roboczy do wyższej prędkości (osłabianie strumienia). Dla SPMSM osłabianie jest możliwe tylko ze względu na $L_d=L_q$ i $i_d$ wpływa na $|\lambda|$, ale korzyści są mniejsze niż w IPMSM [T, Morimoto i in., 1994].

Równanie (6.2) jest podstawą przy wyznaczaniu $i_d^*$ w osłabianiu strumienia: zadaję $i_d^*$ najmniejszy spośród tych, które mieszczą się w elipsie przy aktualnym $\omega_e$ i ograniczeniu prądowym [P].

### 6.4 Ograniczenie zmian napięcia

Maksymalna zmiana wektora napięcia między okresami jest ograniczona przez różnicę dwóch sąsiednich wektorów aktywnych:

$$
\|\mathbf{u}_k-\mathbf{u}_{k-1}\|\le\frac{2V_{dc}}{3}\cdot\sqrt{\cdot}\;\;\text{(rząd wielkości)}.
$$

Dokładniej: skok wektora między dwoma sąsiednimi wierzchołkami sześciokąta ma długość $2V_{dc}/3$ (bok sześciokąta foremnego o promieniu $2V_{dc}/3$ ma długość równą promieniowi). Ograniczenie $\|\Delta\mathbf{u}\|\le 2V_{dc}/3$ jest więc naturalne dla pojedynczego okresu [T]. Jest to przybliżenie, bo rzeczywisty skok zależy od modulatora i dwóch okresów.

### 6.5 Porównanie: pełne ograniczenia, bez jawnych ograniczeń, jednokrokowe analityczne

| Kryterium | Pełne ograniczenia (W4) | Bez jawnych ograniczeń (W3) | Jednokrokowe analityczne (W1) |
|---|---|---|---|
| Ograniczenie napięcia | jawne (6.1) | brak (saturacja po stronie modulatora) | brak lub rzut po optymalizacji |
| Optymalność w horyzoncie | tak | tak (bez ograniczeń) | tak tylko w horyzoncie 1 |
| Obciążenie obliczeniowe | wysokie | średnie | niskie |
| Ryzyko rozbieżności predykcji | niskie | wyższe przy saturacji | wyższe przy saturacji |
| Obsługa osłabiania | naturalna | ograniczona | wymaga rzutu i logiki |

### 6.6 Konsekwencje pominięcia ograniczeń

1. **Predykcja nie uwzględnia saturacji.** Optymalizator zakłada napięcie spoza sześciokąta, falownik je obcina. Rzeczywisty przebieg prądu różni się od przewidywanego, a sterowanie w następnym kroku jest liczone z błędnego stanu.
2. **Brak osłabiania strumienia.** Referencja $i_d^*$ nie jest zgodna z ograniczeniem (6.2), więc prąd nie może być śledzony, a wektor napięcia jest obcinany. Skutkiem jest zmniejszony moment i ewentualnie niestabilność w zakresie wysokich prędkości.
3. **Brak ograniczenia prądu.** Przy dużych błędach i małym $\mathbf{W}$ optymalne napięcie może dać prąd przekraczający prąd znamionowy. Przy deadbeat (sekcja 7.4) skok jest szczególnie groźny.
4. **Brak stałego błędu bez integratora.** Bez ograniczeń problem jest stabilny, ale przy błędach parametrów pozostaje stały błąd stanu ustalonego (sekcja 9.4). Konieczne jest kompensowanie zakłóceń [T/U].
5. **Oscylacje przy saturacji.** Przy przemodulowaniu rzeczywiste napięcie różni się od zadanego, a MPC reaguje na błąd w kolejnym kroku, co może wprowadzić przeregulowanie lub ograniczony cykl graniczny.

---

## 7. Wariant jednokrokowy CCS-MPC

### 7.1 Wyprowadzenie rozwiązania analitycznego

Z (5.2) i z opóźnieniem jednego okresu przy $N=1$ przewidywany stan w chwili $k+2$ wynosi:

$$
\mathbf{x}_{k+2}=\mathbf{\Phi}\hat{\mathbf{x}}_{k+1}+\mathbf{\Gamma}\mathbf{u}_k+\mathbf{\Psi}=\mathbf{a}_k+\mathbf{\Gamma}\mathbf{u}_k,\qquad \mathbf{a}_k:=\mathbf{\Phi}\hat{\mathbf{x}}_{k+1}+\mathbf{\Psi}. \tag{7.1}
$$

Wektor $\mathbf{a}_k$ jest znany przed obliczeniem $\mathbf{u}_k$. Funkcja kosztu z karą za zmianę:

$$
J(\mathbf{u})=(\mathbf{r}-\mathbf{a}-\mathbf{\Gamma}\mathbf{u})^T\mathbf{Q}(\mathbf{r}-\mathbf{a}-\mathbf{\Gamma}\mathbf{u})+(\mathbf{u}-\mathbf{u}_{k-1})^T\mathbf{W}_\Delta(\mathbf{u}-\mathbf{u}_{k-1}).
$$

Gradient:

$$
\frac{\partial J}{\partial\mathbf{u}}=-2\mathbf{\Gamma}^T\mathbf{Q}(\mathbf{r}-\mathbf{a}-\mathbf{\Gamma}\mathbf{u})+2\mathbf{W}_\Delta(\mathbf{u}-\mathbf{u}_{k-1})=0.
$$

Porządkując:

$$
\big(\mathbf{\Gamma}^T\mathbf{Q}\mathbf{\Gamma}+\mathbf{W}_\Delta\big)\mathbf{u}=\mathbf{\Gamma}^T\mathbf{Q}(\mathbf{r}-\mathbf{a})+\mathbf{W}_\Delta\mathbf{u}_{k-1}.
$$

Hesjan $\mathbf{\Gamma}^T\mathbf{Q}\mathbf{\Gamma}+\mathbf{W}_\Delta\succ0$ (przy $\mathbf{Q},\mathbf{W}_\Delta\succ0$ i $\mathbf{\Gamma}$ nieosobliwej), więc rozwiązanie jest minimum globalnym:

$$
\boxed{\;\mathbf{u}_k^*=\big(\mathbf{\Gamma}^T\mathbf{Q}\mathbf{\Gamma}+\mathbf{W}_\Delta\big)^{-1}\big[\mathbf{\Gamma}^T\mathbf{Q}(\mathbf{r}-\mathbf{a}_k)+\mathbf{W}_\Delta\mathbf{u}_{k-1}\big]\;} \tag{7.2}
$$

Dla $\mathbf{W}_\Delta=\mathbf{W}$ i bez kary za zmianę, przy $\mathbf{u}_{k-1}$ pominiętym, otrzymujemy wariant W1:

$$
\mathbf{u}_k^*=\big(\mathbf{\Gamma}^T\mathbf{Q}\mathbf{\Gamma}+\mathbf{W}\big)^{-1}\mathbf{\Gamma}^T\mathbf{Q}(\mathbf{r}-\mathbf{a}_k). \tag{7.3}
$$

### 7.2 Sprzężenia między osiami d-q

Z (5.1) i (2.2) dla krótkiego okresu $T_s$ rozwijam macierz $\mathbf{\Gamma}$ w szereg:

$$
\mathbf{\Gamma}=\Big(T_s\mathbf{I}+\frac{T_s^2}{2}\mathbf{A}+\dots\Big)\mathbf{B}.
$$

Pozadiagonalne elementy $\mathbf{\Gamma}$ pochodzą od $\mathbf{A}$, a więc od $\omega_e$:

$$
\Gamma_{12}\approx\frac{T_s^2}{2}\,\frac{\omega_eL_q}{L_d}\cdot\frac{1}{L_q}=\frac{T_s^2\omega_e}{2L_d},\qquad \Gamma_{21}\approx-\frac{T_s^2\omega_e}{2L_q}.
$$

Są one rzędu $(\omega_eT_s)\cdot(T_s/L)$, czyli małe, ale nie zerowe. Dla $\omega_e=2\pi\cdot1000$ rad/s i $T_s=50\,\mu$s mamy $\omega_eT_s\approx0{,}31$, więc sprzężenie w $\mathbf{\Gamma}$ nie jest już zaniedbywalne przy ścisłej dokładności [T].

**Konsekwencja.** Zapis (7.2) uwzględnia sprzężenia automatycznie przez $\mathbf{\Gamma}$ i $\mathbf{\Psi}$. Nie ma potrzeby dodatkowej kompensacji (feedforward), choć w praktyce człon $\mathbf{\Psi}$ jest najważniejszym sprzężeniem (back-EMF) [T].

### 7.3 Przypadek z regularyzacją sterowania

Dla $\mathbf{W}\succ0$ i $\mathbf{Q}\succ0$ rozwiązanie (7.3) jest jednoznaczne. Dla diagonalnych $\mathbf{Q}=\mathrm{diag}(q_d,q_q)$, $\mathbf{W}=\mathrm{diag}(w_d,w_q)$ i pomijając sprzężenia w $\mathbf{\Gamma}$ ($\mathbf{\Gamma}\approx\mathrm{diag}(g_d,g_q)$, $g_d=T_s/L_d$, $g_q=T_s/L_q$):

$$
u_{d}^*=\frac{q_dg_d}{q_dg_d^2+w_d}\,(r_d-a_d),\qquad u_{q}^*=\frac{q_qg_q}{q_qg_q^2+w_q}\,(r_q-a_q). \tag{7.4}
$$

Interpretacja: współczynnik wzmocnienia $\frac{q g}{q g^2+w}$ jest mniejszy od $1/g$ i dąży do $1/g$ przy $w\to0$ (deadbeat). Przy dużej wadze $w$ wzmocnienie jest małe i reakcja jest wolna.

### 7.4 Związek z deadbeat i predykcyjnym sterowaniem prądem

Dla $\mathbf{W}\to0$ w (7.3) otrzymujemy $\mathbf{u}^*=\mathbf{\Gamma}^{-1}(\mathbf{r}-\mathbf{a})$, czyli sterowanie typu **deadbeat**, które w jednym kroku zeruje błąd predykcji (przy poprawnym modelu). Jest to znane jako **predictive current control (PCC)** lub deadbeat current control. Morel i in. [2009] porównują takie schematy; Kennel i Linke oraz Kouro i in. [2009] opisują ich zastosowanie w napędach [T/P].

**Wada deadbeat [T].** Dla wejścia $\mathbf{u}^*$ z $\mathbf{W}=0$ wymagane napięcie jest szczególnie duże przy błędach parametrów (zob. 9.4), a zakłócenia i szum pomiarowy są wzmacniane. Z tego powodu $\mathbf{W}\succ0$ jest stosowane praktycznie.

### 7.5 Rozwiązania zamknięte przy ograniczeniach nieliniowych

**Kiedy istnieje rozwiązanie zamknięte?**
- Bez ograniczeń: zawsze, wzór (7.2)/(7.3).
- Z ograniczeniem kołowym $\|\mathbf{u}\|\le U$ i $\mathbf{M}=\mathbf{\Gamma}^T\mathbf{Q}\mathbf{\Gamma}+\mathbf{W}\propto\mathbf{I}$: rzut radialny, $\mathbf{u}^*=U\mathbf{u}_0/\|\mathbf{u}_0\|$ jeśli $\|\mathbf{u}_0\|>U$.
- Z ograniczeniem kołowym i $\mathbf{M}$ nie proporcjonalnym do $\mathbf{I}$ (typowo dla IPMSM, gdzie $g_d\ne g_q$): minimalizacja kwadratu w metryce $\mathbf{M}$ na kuli wymaga znalezienia mnożnika Lagrange'a $\mu\ge0$ z $(\mathbf{M}+\mu\mathbf{I})\mathbf{u}=\mathbf{g}$ i $\|\mathbf{u}\|=U$. Jest to problem podobszaru zaufania (trust-region subproblem). Rozwiązuje się go metodą Newtona w jednej zmiennej $\mu$ [T, Nocedal i Wright, 2006].
- Z sześciokątem (6.1): problem ma 2 zmienne i 6 ograniczeń liniowych. Rozwiązanie jest jednym z: punktu nieograniczonego (jeśli dopuszczalny), rzutu na krawędź (6 rzutów analitycznych) lub wierzchołka (6 punktów). Wybieram dopuszczalne minimum kosztu. Procedura jest skończona i ma stały czas wykonania [T].

**Ograniczenia rozwiązania analitycznego.** Rzut po optymalizacji nieograniczonej nie daje optimum w sensie ograniczonego QP. Rzut „na sucho" jest suboptymalny, ale zwykle wystarczający dla W1, jeśli ograniczenia są rzadko aktywne. Przy częstych przekroczeniach (osłabianie) zaleca się przejście do W4 lub jawną logikę osłabiania.

### 7.6 Różne podejścia do wariantu jednokrokowego

| Podejście | Model predykcji | Kryterium | Ograniczenia | Złożoność | Uwagi |
|---|---|---|---|---|---|
| Deadbeat (PCC) | $\mathbf{x}_{k+2}=\mathbf{r}$ | brak / implicit | rzut | bardzo niska | wrażliwy na parametry |
| Ważony jednokrokowy (W1) | (7.1) | $\mathbf{Q},\mathbf{W}$ | rzut | niska | kompromis dokładności i wzmocnienia |
| Z karą Δu (W2) | (7.1) | + $\mathbf{W}_\Delta$ | rzut | niska | wygładza sterowanie |
| Z integratorem (zakłócenia) | rozszerzony stan | + $\mathbf{Q}$ dla zakłócenia | rzut | niska | eliminuje stały błąd (9.4) |

**Równoważność z regulatorem stanu.** Wzór (7.3) jest liniowym prawem sterowania $\mathbf{u}_k=\mathbf{K}_1(\mathbf{r}-\mathbf{x}_k)+\mathbf{K}_2\mathbf{u}_{k-1}+\dots$, gdzie $\mathbf{K}_1$ zawiera $\mathbf{\Phi}$, $\mathbf{\Gamma}$ i $\mathbf{\Psi}$. Oznacza to, że nieograniczony W1 jest liniowym regulatorem stanu bez całkowania, czyli wykazuje błąd stanu ustalonego przy niezgodności modelu. Dodanie członu całkującego (np. obserwator zakłócenia) jest konieczne, jeśli wymagany jest zerowy błąd [T].

---

## 8. Regulacja prędkości i równanie mechaniczne

### 8.1 Wariant 1: nadrzędny regulator PI

**Równanie PI.** Błąd prędkości $e_\omega=\omega_m^*-\omega_m$. Dyskretyzacja metodą Tustina (lub prostokątów wstecz):

$$
i_q^{*}(k)=\mathrm{sat}\big(i_q^{*,\text{unsat}}(k)\big),\qquad i_q^{*,\text{unsat}}(k)=K_p e_\omega(k)+I(k),\qquad I(k)=I(k-1)+K_iT_se_\omega(k).
$$

**Anti-windup (back-calculation).** Gdy wyjście jest nasycone, całka jest korygowana: $I(k)=I(k-1)+K_iT_se_\omega(k)+K_{aw}(i_q^*-i_q^{*,\text{unsat}})$. Bez tej korekty wzrasta ryzyko przeregulowania przy ograniczeniu prądu (windup) [T/P].

**Ograniczenie wartości zadanej prądu.** Zakres $i_q^*$ wynika z:
- ograniczenia prądowego: $|i_q^*|\le\sqrt{I_{\max}^2-i_d^{*2}}$,
- ograniczenia napięciowego (6.2) przy bieżącym $\omega_e$,
- ograniczenia termicznego (limit długotrwały).

Ograniczenie jest zapisane w PI, a jego wartość obliczana przez moduł wyznaczania referencji [P].

**MTPA dla IPMSM.** Dla stałego momentu $T_e$ przy minimalnej amplitudzie prądu, z warunku stacjonarności (tangencja okręgu prądowego do krzywej momentu) i z (1.7) wyprowadzamy:

$$
\Delta(i_d^2-i_q^2)+\psi_f i_d=0,\qquad \Delta=L_d-L_q.
$$

Rozwiązanie względem $i_d$ (dla danego $i_q$):

$$
i_d^{\text{MTPA}}=\frac{\psi_f-\sqrt{\psi_f^2+4(L_q-L_d)^2i_q^2}}{2(L_q-L_d)}. \tag{8.1}
$$

Wyprowadzenie: z $\nabla T\parallel(i_d,i_q)$ z (1.7) (bez stałych) mamy $\Delta i_q\cdot i_q-(\psi_f+\Delta i_d)i_d=0$, czyli $\Delta(i_q^2-i_d^2)=\psi_f i_d$; przekształcając do kwadratu względem $i_d$ otrzymujemy (8.1) dla gałęzi o właściwym znaku [T, Morimoto i in., 1994]. Dla SPMSM $i_d^{\text{MTPA}}=0$.

**Przydatność.** Wariant 1 jest najczęściej stosowany w przemyśle, ponieważ łączy sprawdzony PI z MPC prądowym. Wymaga strojenia dwóch pętli, a w pętli prądowej nie ma zakłóceń dynamicznych od prędkości (poza back-EMF w $\mathbf{\Psi}$).

### 8.2 Wariant 2: bezpośrednie uwzględnienie dynamiki mechanicznej

**Model.** Stan $\mathbf{x}=[i_d,i_q,\omega_m]^T$ z (2.4). Dyskretyzacja metodą Eulera w przód dla prędkości:

$$
\omega_{m,k+1}=\omega_{m,k}+\frac{T_s}{J}\Big[\tfrac32p\big(\psi_fi_{q,k}+(L_d-L_q)i_{d,k}i_{q,k}\big)-T_{L,k}-B\omega_{m,k}\Big]. \tag{8.2}
$$

**Predykcja prędkości.** Wraz z prądami przewidywany jest $\omega_m$. Jednak zmienność $\omega_m$ w czasie horyzontu jest znikoma: przy $J/B\sim 50$–$500$ ms i $T_s=50\,\mu$s, w 10 krokach zmiana wynosi $\sim10^{-3}$ względnego błędu. Gradient kosztu względem $\mathbf{u}$ przez ścieżkę prędkości jest więc bardzo mały [T].

**Wpływ momentu obciążenia.** $T_L$ wchodzi tylko do (8.2). Jeśli nie jest mierzony, należy go estymować (obserwator zakłócenia z dodatkowym stanem $T_L$ o modelu błądzenia losowego). W horyzoncie krótkim wpływ $T_L$ na predykcję prądów jest zerowy, więc MPC nie może go skompensować bez stanu zakłócenia [T/P].

**Funkcja kosztu.** $J=\sum_i\big[(\mathbf{r}_{i}-\mathbf{x}_{k+i})^T\mathbf{Q}(\cdot)+w_\omega(\omega^*-\omega_{m,k+i})^2\big]+\sum\mathbf{u}^T\mathbf{W}\mathbf{u}$. Z powodu nieliniowości (iloczyny w (2.4)) problem jest nieliniowy i jego rozwiązanie wymaga linearyzacji lub zamrożenia $\omega$ w horyzoncie (quasi-LPV, [U]).

**Problemy praktyczne.**
- Długi horyzont (potrzebny, aby prędkość wpływała na sterowanie) to dziesiątki–setki kroków przy 20 kHz: nierealne na STM32G4 w pętli 50 µs.
- Dobór wagi $w_\omega$ wymaga kompromisu między błędem prędkości a dynamiką prądów; zmiany wagi zmieniają sens fizyczny kosztu.
- Powstaje sprzężenie niestabilności: optymalizacja prądów zależy od prędkości, a prędkość od prądów; bez analizy ryzyko oscylacji rośnie.

### 8.3 Porównanie wariantów i wybór dla STM32

| Kryterium | Wariant 1 (PI + MPC prądowy) | Wariant 2 (zintegrowany) |
|---|---|---|
| Złożoność obliczeniowa | niska w pętli szybkiej, PI tanie | wysoka (nieliniowa predykcja, długi horyzont) |
| Dynamika prędkości | przewidywalna, strojona PI | teoretycznie lepsza, praktycznie trudna |
| Odporność na $T_L$ | całkowanie w PI | wymaga obserwatora zakłócenia |
| Ograniczenia | jawne w prądach, osobno w PI | jawne w całości |
| Strojenie | dwa zestawy parametrów | wagi kosztu i horyzont |
| Realność na STM32G4 przy 10–20 kHz | wysoka | niska (chyba że multi-rate, W7) |

**Rekomendacja [P].** Wariant 1 (lub W7: zewnętrzny MPC prędkości przy 1–2 kHz z modelem mechanicznym) jest najbardziej praktyczny.

---

## 9. Dyskretyzacja i implementacja numeryczna

### 9.1 Metody dyskretyzacji

Model ciągły (2.2) przy zamrożonym $\omega_e$ ma postać $\dot{\mathbf{x}}=\mathbf{A}\mathbf{x}+\mathbf{B}\mathbf{u}+\mathbf{E}$. Oznaczam $\mathbf{x}_k=\mathbf{x}(kT_s)$.

**(a) Euler w przód.**

$$
\mathbf{x}_{k+1}=(\mathbf{I}+T_s\mathbf{A})\mathbf{x}_k+T_s\mathbf{B}\mathbf{u}_k+T_s\mathbf{E}. \tag{9.1}
$$

Błąd lokalny: $O(T_s^2)$. Wartości własne macierzy $\mathbf{I}+T_s\mathbf{A}$ to $1+T_s\lambda_{1,2}$. Dla SPMSM $\lambda=-R_s/L_s\pm j\omega_e$, więc $|1+T_s\lambda|^2=(1-T_sR_s/L_s)^2+T_s^2\omega_e^2$. Dla małego $T_s$:

$$
|1+T_s\lambda|\approx\sqrt{1+(\omega_eT_s)^2}-\frac{T_sR_s}{L_s}\quad\text{(z dokładnością pierwszego rzędu)}.
$$

Zatem składowa obrotowa jest **wzmacniana** przez czynnik $\sqrt{1+(\omega_eT_s)^2}$ w każdym kroku. Dla $\omega_e=2\pi\cdot500$ rad/s i $T_s=50\,\mu$s: $\omega_eT_s\approx0{,}157$, wzmocnienie $\approx1{,}012$ (1,2% na okres). Dla $\omega_e=2\pi\cdot1000$ rad/s: $\omega_eT_s\approx0{,}314$, wzmocnienie $\approx1{,}048$ (4,8% na okres). Efekt kumuluje się w horyzoncie, więc euler w przód jest **niezalecany przy wysokich prędkościach** lub wymaga małego $T_s$ [T].

**(b) Euler wstecz.**

$$
(\mathbf{I}-T_s\mathbf{A})\mathbf{x}_{k+1}=\mathbf{x}_k+T_s\mathbf{B}\mathbf{u}_k+T_s\mathbf{E}.
$$

Wzmocnienie obrotowe wynosi $1/\sqrt{1+(\omega_eT_s)^2}$, czyli jest **tłumione**. Jest to symetryczny błąd do Eulera w przód. Jednokrokowe MPC z (9.1) ma kompensowane wzmocnienie, a tu występuje tłumienie niefizyczne [T].

**(c) Metoda trapezów (Tustin).**

$$
\Big(\mathbf{I}-\tfrac{T_s}{2}\mathbf{A}\Big)\mathbf{x}_{k+1}=\Big(\mathbf{I}+\tfrac{T_s}{2}\mathbf{A}\Big)\mathbf{x}_k+\tfrac{T_s}{2}\mathbf{B}(\mathbf{u}_k+\mathbf{u}_{k+1})+T_s\mathbf{E}.
$$

Dla czystej rotacji ($\mathbf{A}$ antysymetryczna) operator $(\mathbf{I}-\tfrac{T}{2}\mathbf{A})^{-1}(\mathbf{I}+\tfrac T2\mathbf{A})$ jest ortogonalny, więc wzmocnienie wynosi dokładnie 1. Kosztem jest zniekształcenie fazowe (przesunięcie $2\arctan(\omega T/2)$ zamiast $\omega T$). Wymaga $\mathbf{u}_{k+1}$, co w MPC jest decyzją (zmienną optymalizacji), więc model staje się bardziej złożony [T].

**(d) Dokładna dyskretyzacja z ZOH.** Z (5.1). Dla macierzy $2\times2$ z wartościami własnymi $\lambda_1\ne\lambda_2$ każda funkcja analityczna $f(\mathbf{A})$ ma postać:

$$
f(\mathbf{A})=\alpha\mathbf{A}+\beta\mathbf{I},\qquad \alpha=\frac{f(\lambda_1)-f(\lambda_2)}{\lambda_1-\lambda_2},\quad\beta=\frac{\lambda_1f(\lambda_2)-\lambda_2f(\lambda_1)}{\lambda_1-\lambda_2}. \tag{9.2}
$$

Uzasadnienie: wzór spełnia $f(\lambda_i)=\alpha\lambda_i+\beta$ dla obu wartości własnych, a z twierdzenia Cayleya–Hamiltona każda funkcja macierzy $2\times2$ jest wielomianem stopnia $\le 1$ w $\mathbf{A}$. Stąd:

- $\mathbf{\Phi}=e^{\mathbf{A}T_s}$: $f(\lambda)=e^{\lambda T_s}$,
- $\mathbf{\Gamma}_0=\int_0^{T_s}e^{\mathbf{A}\sigma}d\sigma$: $f(\lambda)=(e^{\lambda T_s}-1)/\lambda$ (dla $\lambda=0$ przyjmujemy granicę $T_s$), a $\mathbf{\Gamma}=\mathbf{\Gamma}_0\mathbf{B}$, $\mathbf{\Psi}=\mathbf{\Gamma}_0\mathbf{E}$.

Wartości własne (2.3) mają postać $\lambda_{1,2}=\tau/2\pm\mu$, $\mu=\sqrt{\rho^2-\omega_e^2}$, $\rho=\tfrac{R_s}{2}\big(\tfrac1{L_d}-\tfrac1{L_q}\big)$. Gdy $\mu^2<0$ (typowe przy wysokiej prędkości), wartości są zespolone i stosuje się wzory trygonometryczne. W praktyce dla STM32 wygodne jest obliczenie funkcji $\mathbf{\Phi},\mathbf{\Gamma}_0$ z (9.2) w arytmetyce rzeczywistej (wzory $\cosh/\sinh$ lub $\cos/\sin$) albo z rozwinięcia Taylora do rzędu 3–4 przy $\|\mathbf{A}T_s\|\ll1$ [T/U].

**Wybór metody [P].** Dla $\omega_eT_s\ll1$ Euler w przód jest tani i wystarczający. Dla $\omega_eT_s\gtrsim0{,}1$ zalecam dokładną dyskretyzację (d) lub tanie przybliżenie Taylora 2–3 rzędu. Tustin jest dobrym kompromisem, jeśli $\mathbf{u}_{k+1}$ i tak jest w optymalizacji.

### 9.2 Opóźnienia

**Źródła opóźnienia.**
1. Opóźnienie obliczeniowe $T_c$ (czas od pomiaru do obliczenia napięcia). Przy stałym $T_s$ i $T_c<T_s$ przyjmuje się jeden okres opóźnienia.
2. Opóźnienie PWM: napięcie zadane w chwili $k$ jest zastosowane w następnym okresie PWM. Średnie napięcie w okresie PWM jest dodatkowo opóźnione o około $T_s/2$ względem chwili próbkowania prądu (efekt uśredniania).
3. Próbkowanie prądu w środku okresu PWM i zapis do rejestrów w granicy okresu.

**Kompensacja.** Konstrukcja (5.2) zakłada jeden okres opóźnienia. Dodatkowe opóźnienie $T_s/2$ modeluje się przez zmianę $\hat{\mathbf{x}}$ o ułamek kroku (predykcja ułamkowa) lub przez wagę $\mathbf{u}_{k-1}$ w stanie. Pomijanie tego efektu daje fazę przesunięcia ok. $\omega_{BW}\cdot T_s/2$ w pętli prądowej [T/U].

**Pasmo a $T_s$.** Opóźnienie dwóch okresów (pomiar + obliczenie + PWM) ogranicza pasmo pętli prądowej. Ostrożny szacunek: pasmo rzędu $f_s/(10\text{–}20)$ przy zachowaniu zapasu fazy. Jest to reguła praktyczna, która wymaga weryfikacji symulacją [U].

### 9.3 Predykcja na kolejną chwilę próbkowania

- **Kąt.** Przy $\omega_e$ estymowanym w chwili $k$ kąt w chwili $k+1$ wynosi $\theta_{e,k+1}=\theta_{e,k}+\omega_{e,k}T_s$ (lub z wygładzoną ekstrapolacją $\hat\omega$). Błąd kąta $\delta\theta$ rotuje wektor napięcia o $\delta\theta$, co daje składową poprzeczną przy napięciu (błąd „dq-crosstalk"). Przykład: $\delta\theta=5^\circ$ przy napięciu $0{,}5V_{dc}$ wprowadza składową $\approx 0{,}04V_{dc}$ w złym kierunku [T].
- **Prędkość.** Predykcja $\omega$ z pochodnej jest wrażliwa na szum. Zalecany jest filtr pierwszego rzędu lub obserwator (EKF, PLL) [P].

### 9.4 Wpływ błędów parametrów na jakość predykcji

**Błąd wzmocnienia $\mathbf{\Gamma}$ (błąd $L_d$, $L_q$).** Niech $\hat{\mathbf{\Gamma}}=\mathbf{\Gamma}(\mathbf I+\boldsymbol\delta)$ (czyli $\mathbf{\Gamma}\hat{\mathbf{\Gamma}}^{-1}=(\mathbf{I}+\boldsymbol\delta)^{-1}$; przyjmijmy mały błąd). W stanie ustalonym (bez zakłóceń, $\mathbf{x}=\mathbf{r}$) napięcie wymagane z modelu wynosi $\mathbf{u}_{ss}=\hat{\mathbf{\Gamma}}^{-1}[(\mathbf{I}-\hat{\mathbf{\Phi}})\mathbf{r}-\hat{\mathbf{\Psi}}]$, a błąd stanu ustalonego:

$$
\mathbf{e}_{ss}=\mathbf{r}-\mathbf{x}^+\approx-\boldsymbol\delta\,\mathbf{\Gamma}\mathbf{u}_{ss}
$$

(przy założeniu $\hat{\mathbf{\Phi}}=\mathbf{\Phi}$, $\hat{\mathbf{\Psi}}=\mathbf{\Psi}$). Oznacza to, że **względny błąd indukcyjności przenosi się na względny błąd napięcia potrzebnego do utrzymania prądu**. Dla $\mathbf{u}_{ss}$ składającego się z członu $R_si$ i $\omega L i$ błąd $L$ o 10% daje błąd składowej $\omega L i$ o 10%. Przy braku całkowania jest to stały błąd prądu [T].

**Błąd strumienia $\psi_f$.** Napięcie w osi q zawiera $\omega_e\psi_f$. Jeśli sterownik zakłada $\hat\psi_f$, to w stanie ustalonym:

$$
i_q=i_q^*+\frac{\omega_e(\hat\psi_f-\psi_f)}{R_s}.
$$

Wynik wynika z: $R_si_q+\omega_e(L_di_d+\psi_f)=v_q^{cmd}=R_s i_q^*+\omega_e(L_di_d+\hat\psi_f)$, a więc $R_s(i_q-i_q^*)=\omega_e(\hat\psi_f-\psi_f)$. Błąd rośnie z prędkością i odwrotnie z $R_s$, co jest silnie niekorzystne przy małej rezystancji i dużych prędkościach. Jest to najważniejszy błąd dla MPC bez całkowania [T].

**Błąd rezystancji.** Błąd $\hat R_s$ daje w stanie ustalonym $\delta i_q\approx\frac{(\hat R_s-R_s)}{R_s}i_q^*$, czyli względny błąd prądu jest równy względnemu błędowi rezystancji. Wpływ jest mniejszy niż błędu $\psi_f$ przy dużej prędkości, ale istotny przy niskiej prędkości i w zakresie momentu znamionowego [T].

**Błąd dynamiki (błąd $\mathbf{\Phi}$).** Wpływa głównie na przeregulowanie i zachowanie przejściowe. Przy deadbeat błąd $\hat{\mathbf{\Gamma}}$ powoduje, że każdy krok nie kończy się w zerze, lecz w resztkowym błędzie $\boldsymbol\delta\,\mathbf{\Gamma}\mathbf{u}$, co może prowadzić do oscylacji (w skrajnych przypadkach do niestabilności przy dużej różnicy).

**Remedium [P].**
- Całkowanie (integral action) w osiach dq lub estymacja zakłócenia $\mathbf{d}$ (stan $\mathbf{x}_{ext}=[\mathbf{x};\mathbf{d}]$) z filtrem Kalmana lub obserwatorem.
- Identyfikacja online (sekcja 11.6).
- Robustne strojenie wag $\mathbf{W}$ (większa waga $\to$ mniejsza wrażliwość na błąd $\mathbf{\Gamma}$).

### 9.5 Dobór czasu próbkowania

- $T_s$ jest zwykle równe okresowi PWM lub jego połowie (przy centrum PWM z podwójną aktualizacją).
- Krótszy $T_s$ zmniejsza błąd dyskretyzacji i pozwala na szybszą pętlę, ale zwiększa obciążenie CPU.
- Kryterium: $\omega_{e,\max}T_s\lesssim 0{,}1$ dla Eulera w przód; dla pozostałych metod ograniczenie jest łagodniejsze.
- Dla $f_{PWM}=20$ kHz i $\omega_{e,\max}=2\pi\cdot1000$ rad/s: $\omega_{e,\max}T_s=0{,}31$, co wymaga dokładnej dyskretyzacji lub Tustina [T].

---

## 10. Praktyczna implementacja CCS-MPC na STM32

### 10.1 Architektura sterownika

Blokowo:
1. **Przetwornik ADC** (wyzwalany przez timer PWM w centrum okresu): prądy $i_a,i_b$ (lub $i_a,i_b,i_c$), napięcie $V_{dc}$, opcjonalnie temperatura.
2. **Korekcja offsetu i skali**: $i_{a}^{cal}=(i_a^{raw}-i_{off})\,k_i$.
3. **Transformacja Clarke** $\to i_{\alpha\beta}$; **Park** $\to i_{dq}$ z $\theta_e$.
4. **Estymator położenia i prędkości**: enkoder (inkrementalny lub absolutny) albo obserwator (PLL, EKF, obserwator prądowy); wyjście $\hat\theta_e,\hat\omega_e$.
5. **Predykcja parametrów**: $\mathbf{\Phi},\mathbf{\Gamma},\mathbf{\Psi}$ z $\hat\omega_e$ (obliczenie w każdym kroku lub z tabeli).
6. **Generator referencji**: $i_d^*$ (MTPA/FW), $i_q^*$ z PI prędkości (wolniejsza pętla).
7. **Regulator CCS-MPC**: obliczenie $\mathbf{u}_{dq}$ (W1–W4).
8. **Inverse Park i inverse Clarke** $\to v_{abc}$ lub bezpośrednio SVPWM $\to$ czasy $T_1,T_2,T_0$.
9. **Kompensacja martwego czasu** i napięcia przewodzenia (opcjonalnie).
10. **Zapis do rejestrów PWM** (np. HRTIM) i do rejestrów komparacji.
11. **Diagnostyka**: limity, watchdog, rejestracja.

### 10.2 Przykładowa kolejność operacji w jednym cyklu sterowania

Cykl wyzwalany zdarzeniem ADC (koniec próbkowania) w przerwaniu o najwyższym priorytecie:

1. Odczyt prądów z ADC (DMA lub bezpośrednio).
2. Korekcja offsetu i skali.
3. Transformacja Clarke i Park z $\theta_{e,k}$.
4. Aktualizacja estymatora: $\hat\omega_{e,k}$, $\hat\theta_{e,k+1}$, $\hat{\mathbf{x}}_{k+1}=\mathbf{\Phi}\mathbf{x}_k+\mathbf{\Gamma}\mathbf{u}_{k-1}+\mathbf{\Psi}$.
5. Obliczenie $\mathbf{\Phi},\mathbf{\Gamma},\mathbf{\Psi}$ (z $\hat\omega$).
6. Obliczenie $\mathbf{a}_k$ i $\mathbf{E}_0$ (wektor predykcji bez sterowania).
7. Rozwiązanie optymalizacji: W1 (7.2), W2, W3 (5.5) lub W4 (QP z (6.1)).
8. Rzut na ograniczenia (dla W1/W2) lub weryfikacja (dla W4).
9. Odwrotna transformacja Park i inverse Clarke (lub bezpośrednio SVPWM).
10. Obliczenie czasów $T_1,T_2,T_0$ i porównań PWM.
11. Zapis rejestrów PWM (z uwzględnieniem martwego czasu).
12. Zapis $\mathbf{u}_k$ do historii ($\mathbf{u}_{k-1}\leftarrow\mathbf{u}_k$).
13. Aktualizacja wolniejszych pętli (np. co $N$ cykli): PI prędkości, MTPA, estymator wolny.

Punkty 4–8 są krytyczne czasowo. Punkty 13 są wykonywane w pętli tła z niższym priorytetem.

### 10.3 Budżet czasu (szacunki)

Przy $f_s=20$ kHz budżet to 50 µs; przy 10 kHz to 100 µs. Szacunki liczby cykli dla STM32G4 (Cortex-M4F @ do 170 MHz, FPU pojedynczej precyzji) są rzędu wielkości i wymagają pomiaru (np. licznik DWT CYCCNT):

| Operacja | Szacunek czasu | Uwagi |
|---|---|---|
| ADC + DMA, odczyt prądów | 1–3 µs | zależy od konfiguracji próbkowania |
| Clarke + Park (z funkcjami sin/cos) | 1–2 µs | sin/cos przez CORDIC lub tabelę |
| Estymator $\hat\omega,\hat\theta$ (prosty) | 0,5–2 µs | bez EKF |
| Obliczenie $\mathbf{\Phi},\mathbf{\Gamma},\mathbf{\Psi}$ (9.2) | 1–3 µs | zależnie od metody |
| W1 (jednokrokowy, bez ograniczeń) | < 1 µs | kilkadziesiąt mnożeń |
| W1 + rzut na sześciokąt | 2–4 µs | 6 krawędzi + wierzchołki |
| W4 QP, $N_c=2$, aktywny zbiór | 5–20 µs | zależy od iteracji |
| SVPWM | 1–2 µs | |
| Zapis PWM, DMA | 1 µs | |
| **Suma (W1 + rzut)** | **~8–15 µs** | ok. 20–30% budżetu przy 50 µs |
| **Suma (W4, $N_c=2$)** | **~15–35 µs** | może być na granicy przy 20 kHz |

Wnioski: W1 i W2 są bezpieczne przy 20 kHz. W4 z $N_c\le 2$–3 jest możliwe, ale wymaga pomiaru najgorszego przypadku i rozważenia 10 kHz. W3 z $N\ge 5$ jest ryzykowny (inwersja macierzy). Wariant W6 nie jest realny przy 20 kHz [U].

### 10.4 Realistyczne warianty dla STM32G4

**Rekomendacja.**
- **Przy 20 kHz:** W2 (jednokrokowy z Δu) lub W1 z rzutem na sześciokąt; pętla prędkości PI przy 1–2 kHz (W5).
- **Przy 10 kHz:** W3 lub W4 z $N_c=2$–3, z pomiarem najgorszego przypadku.
- **Dla pracy z osłabianiem strumienia:** W4 z $N_c=1$ lub W1 z analitycznym rzutem na sześciokąt i logiką $i_d^*$.
- **W7:** możliwe, jeśli zewnętrzna pętla MPC prędkości jest wykonywana co $N$ cykli.

**Wykorzystanie sprzętu G4 [U].**
- FPU pojedynczej precyzji: operacje w `float32`. Podwójna precyzja jest programowa i zbyt wolna.
- CORDIC: sin/cos/atan dla transformacji i kąta.
- HRTIM: wysoka rozdzielczość PWM, centrum okresu, synchronizacja z ADC.
- Pamięć: macierze $2\times2$ i $2N\times2N$ są małe, nie ma potrzeby dynamicznej alokacji.

### 10.5 Problemy implementacyjne i kompromisy

1. **Precyzja i skalowanie.** Wartości prądów (0–10 A), napięcia (0–50 V), $\omega$ (0–1000 rad/s) mają różne skale. Zaleca się przeskalowanie do wielkości bezwymiarowych (per-unit) i unikanie dzielenia w pętli szybkiej.
2. **Stałe czasu wykonania.** Optymalizator wymaga stałej liczby iteracji (lub limitu) do analizy najgorszego przypadku. Stosuje się wcześniejsze przerwanie i wartość zapasową.
3. **Inwersje macierzy.** Zamiast odwracać $\mathfrak{G}^T\bar{\mathbf{Q}}\mathfrak{G}+\bar{\mathbf{W}}$ w każdym kroku, lepiej rozwiązać układ liniowy (rozkład Cholesky'ego) lub użyć gotowych gradientów przy QP.
4. **Martwy czas i spadek napięcia na tranzystorach.** Błąd napięcia rzędu $V_{dc}\,t_d\,f_{PWM}$ (z dokładnym współczynnikiem zależnym od strategii) zmienia się ze znakiem prądu. Kompensacja zmniejsza błąd stanu ustalonego (sekcja 9.4) [T/U].
5. **Pomiar prądów.** Pomiar w środku okresu PWM, filtrowanie anty-aliasingowe, kalibracja offsetów przy wyłączonym falowniku.
6. **Kąt elektryczny.** Pomiar w chwili próbkowania musi być zgodny z kątem użytym w Park; różnica daje błąd (9.3).
7. **Ograniczenia zmiennych.** Każda zmienna sterująca musi być ograniczona przed zapisem do PWM (ochrona przed przepełnieniem).
8. **Prędkość obliczeń a dokładność.** Mniejsze $N$ i prostsza dyskretyzacja to niższy koszt, ale większy błąd predykcji.
9. **Diagnostyka.** Rejestracja $\mathbf{u}_k$, $\mathbf{x}_k$, czasu wykonania i liczby iteracji QP pozwala ocenić poprawność w czasie rzeczywistym.

---

## 11. Identyfikacja parametrów PMSM

### 11.1 Rezystancja uzwojeń $R_s$

**Znaczenie.** Strata omowa i człon dyssypacyjny w (2.1). Wpływa na błąd stanu ustalonego (9.4) i na tłumienie.

**Metoda: prąd stały.** Podaję stały prąd $I$ przez dwie fazy (połączenie gwiazdy: przez dwa zaciski, wtedy $R_{LL}=2R_s$) i mierzę spadek napięcia $U$. Wtedy $R_{LL}=U/I$, $R_s=R_{LL}/2$. Dla pomiaru z pominięciem indukcyjności prąd musi się ustalić (czas $\gg L/R$). Przy pomiarze bez wirnika zablokowanego występują ustalenia wirnika; wykonuje się test w różnych pozycjach lub z zablokowanym wirnikiem w stałym położeniu [T].

**Korekcja temperatury.** $R(T)=R_0[1+\alpha_{Cu}(T-T_0)]$, z $\alpha_{Cu}\approx 0{,}0039\,\mathrm{K}^{-1}$ przy $T_0=20\,^\circ$C (współczynnik dla miedzi, typowy) [T].

**Sprzęt.** Zasilacz DC z regulacją prądu, miernik napięcia i prądu (dokładność klasy 0,1–0,5%), termometr (czujnik w uzwojeniu lub termistor).

**Wpływ niedokładności.** Patrz (9.4): błąd $R_s$ wpływa na błąd stanu ustalonego proporcjonalnie do $i$, a na dynamikę mało.

### 11.2 Indukcyjności $L_d$ i $L_q$

**Znaczenie.** Sprzężenia krzyżowe, moment reluktancyjny i wpływ na predykcję (9.4).

**Metoda 1: skok napięcia przy zablokowanym wirniku.** Wirnik ustawiony w osi d (lub q) przez prąd stały, a następnie skok napięcia wzdłuż tej osi przy $\omega=0$. Z (2.1) przy $\omega=0$:

$$
L_d\frac{di_d}{dt}=v_d-R_si_d\quad\Rightarrow\quad i_d(t)=\frac{v_d}{R_s}\big(1-e^{-R_st/L_d}\big).
$$

Dopasowanie stałej czasu $\tau=L_d/R_s$ daje $L_d=R_s\tau$. Analogicznie dla osi q z $\omega=0$ i wirnikiem ustawionym w osi q [T].

**Metoda 2: pomiar impedancji w funkcji położenia.** Wirnik zablokowany, sinusoidalne napięcie o częstotliwości $f_m$ w różnych położeniach $\theta$. Impedancja $Z(\theta)$ zawiera harmoniczną $2\theta$. Z dopasowania do (1.5) (w zakresie 2. harmonicznej): $L_{\text{av}}$ i $L_\Delta$, a następnie $L_d=L_{\text{av}}+L_\Delta$, $L_q=L_{\text{av}}-L_\Delta$. Dla SPMSM $L_\Delta\approx0$ [T].

**Metoda 3: identyfikacja w ruchu (RLS, sekcja 11.6).**

**Sprzęt.** Źródło napięcia DC o znanym napięciu, pomiar prądów o wysokiej rozdzielczości (próbkowanie co $T_s$), pozycjonowanie wirnika (enkoder lub inny sposób ustawienia), miernik LCR (dla metody 2).

**Uwagi praktyczne [U].** Nasycenie zmienia $L_d$ z prądem; wymagane są testy przy różnych amplitudach. Pomiar napięcia z falownika wymaga kompensacji martwego czasu.

**Wpływ niedokładności.** Patrz (9.4): błąd $L$ przekłada się na błąd napięcia wymaganego w stanie ustalonym.

### 11.3 Strumień magnesów $\psi_f$ (SEM)

**Znaczenie.** Moment $T_e=\tfrac32p\psi_fi_q$ (1.6) i człon back-EMF w (2.1).

**Metoda: SEM przy stałej prędkości (bez obciążenia).** Napędzam wirnik zewnętrznie ze stałą prędkością $\omega_m$ i mierzę międzyfazowe napięcie indukowane $E_{LL,\text{rms}}$ (w stanie jałowym). Dla zasilania bez prądu: $v_{abc}=e_{abc}$, a amplituda fazowa SEM wynosi $E_{ph,pk}=\omega_e\psi_f$. Stąd:

$$
\psi_f=\frac{E_{ph,pk}}{\omega_e}=\frac{\sqrt2E_{ph,\text{rms}}}{p\,\omega_m}=\sqrt{\frac23}\,\frac{E_{LL,\text{rms}}}{p\,\omega_m}. \tag{11.1}
$$

Wyprowadzenie: $E_{ph,\text{rms}}=E_{LL,\text{rms}}/\sqrt3$, a $\sqrt2/\sqrt3=\sqrt{2/3}$ [T].

**Uwagi.** SEM zawiera harmoniczne; należy użyć składowej podstawowej (FFT lub filtracja). Pomiar przy dwóch prędkościach weryfikuje liniowość $\psi_f$ względem $\omega$.

**Sprzęt.** Silnik napędowy z regulacją prędkości lub dynamometr, rejestrator napięcia i enkoder (do pomiaru $\omega_m$ i $p$).

**Wpływ niedokładności.** Błąd $\psi_f$ daje błąd prądu $\omega_e\delta\psi/R_s$ w stanie ustalonym (9.4); jest to najbardziej krytyczny parametr dla MPC bez całkowania.

### 11.4 Moment bezwładności $J$ i tarcie $B$

**Znaczenie.** Dynamika mechaniczna (1.8). Istotne dla W5 (strojenie PI) i W6 (predykcja prędkości).

**Metoda: wybieg (coast-down) z identyfikacją regresji.** Silnik rozpędzony, odłączony od napięcia (lub z kontrolowanym momentem $T_e$). Z (1.8) przy $T_e$ znanym:

$$
\frac{d\omega_m}{dt}=\frac{1}{J}T_e-\frac{B}{J}\omega_m-\frac{T_L}{J}.
$$

Regresja: $\dot\omega_m=\boldsymbol\varphi^T\boldsymbol\theta$ z $\boldsymbol\varphi=[\omega_m,\;1,\;T_e]^T$, $\boldsymbol\theta=[-B/J,\;-T_L/J,\;1/J]^T$. Estymacja MNK daje $J$, $B$ i $T_L$ jednocześnie (jeśli $T_L$ jest stałe) [T].

**Metoda: stan ustalony.** Przy stałej prędkości $\omega_s$ i znanym $T_e$: $B=(T_e-T_L)/\omega_s$. Wybieg daje $J$ z zaniku prędkości przy $B$ znanym [T].

**Sprzęt.** Enkoder o wysokiej rozdzielczości (do obliczania $d\omega/dt$), pomiar prądów (do $T_e$), kontrolowane obciążenie lub znana bezwładność dodatkowa.

**Uwaga [U].** Tarcie Coulomba i nieliniowe tarcie (stick-slip) nie są modelowane przez $B$. Dla precyzyjnej regulacji niskich prędkości należy je uwzględnić.

**Wpływ niedokładności.** Błąd $J$ wpływa na strojenie PI i na predykcję prędkości (W6), a w W5 praktycznie tylko na strojenie. Błąd $B$ wpływa na błąd stanu ustalonego prędkości przy zmiennym obciążeniu.

### 11.5 Liczba par biegunów $p$

**Metoda 1: z enkodera.** Liczba impulsów na jeden obrót elektryczny (np. impulsy indeksu lub sygnał Halla) porównywana z obrotami mechanicznymi. $p=\omega_e/\omega_m$.

**Metoda 2: z częstotliwości SEM.** Częstotliwość napięcia indukowanego $f_e$ przy prędkości $n$ [obr/s]: $p=f_e/n$.

**Metoda 3: z pomiaru przy znanym $\omega_m$.** Przy znanej prędkości mechanicznej i zmierzonej częstotliwości zasilania.

**Wpływ niedokładności.** Błąd $p$ przesuwa predykcję kąta i zniekształca $\omega_e$; błąd $p$ zmienia skalę momentu w (1.7) i predykcję $\omega$ w W6. Kąt elektryczny jest błędny o $(\delta p)\theta_m$, co przy $\theta_m$ dużym jest bardzo szkodliwe [T].

### 11.6 Metody online i offline; RLS i EKF

**Podejście offline.** Pomiary w ustalonych warunkach (sekcje 11.1–11.5). Zalety: prostota, powtarzalność, brak obciążenia CPU w czasie pracy. Wady: parametry zmieniają się z temperaturą i nasyceniem; testy wymagają sprzętu.

**Podejście online.** Estymacja w czasie pracy. Zalety: adaptacja do temperatury i nasycenia. Wady: wymaga pobudzenia (persistency of excitation), może być niestabilna, obciąża CPU.

**Rekurencyjna metoda najmniejszych kwadratów (RLS).** Model regresyjny. Stosuję równania (2.1) w postaci dyskretnej z różnicą wsteczną $\frac{di}{dt}\approx\frac{i_k-i_{k-1}}{T_s}$:

$$
\begin{aligned}
v_{d,k}&=R_si_{d,k}+L_d\frac{i_{d,k}-i_{d,k-1}}{T_s}-\omega_{e,k}L_qi_{q,k},\\
v_{q,k}&=R_si_{q,k}+L_q\frac{i_{q,k}-i_{q,k-1}}{T_s}+\omega_{e,k}L_di_{d,k}+\omega_{e,k}\psi_f.
\end{aligned}
$$

Wektor parametrów $\boldsymbol\theta=[R_s,L_d,L_q,\psi_f]^T$, regresory:

$$
\boldsymbol\varphi_{d,k}=\Big[i_{d,k},\;\tfrac{i_{d,k}-i_{d,k-1}}{T_s},\;-\omega_{e,k}i_{q,k},\;0\Big]^T,\qquad \boldsymbol\varphi_{q,k}=\Big[i_{q,k},\;0\cdot,\;\tfrac{i_{q,k}-i_{q,k-1}}{T_s},\;\omega_{e,k}\Big]^T
$$

(w $\boldsymbol\varphi_{q,k}$ drugi element to $\omega_{e,k}i_{d,k}$, a nie zero; przy zapisie prawidłowym: $\boldsymbol\varphi_{q,k}=[i_{q,k},\;\omega_{e,k}i_{d,k},\;\tfrac{i_{q,k}-i_{q,k-1}}{T_s},\;\omega_{e,k}]^T$).

Dla każdej próbki aktualizuję $\boldsymbol\theta$ dwukrotnie (osobno dla $v_d$ i $v_q$):

$$
\mathbf{K}_k=\frac{\mathbf{P}_{k-1}\boldsymbol\varphi_k}{\nu+\boldsymbol\varphi_k^T\mathbf{P}_{k-1}\boldsymbol\varphi_k},\quad \hat{\boldsymbol\theta}_k=\hat{\boldsymbol\theta}_{k-1}+\mathbf{K}_k\big(y_k-\boldsymbol\varphi_k^T\hat{\boldsymbol\theta}_{k-1}\big),\quad \mathbf{P}_k=\frac{1}{\nu}\big(\mathbf{P}_{k-1}-\mathbf{K}_k\boldsymbol\varphi_k^T\mathbf{P}_{k-1}\big), \tag{11.2}
$$

gdzie $\nu\in(0,1]$ to współczynnik zapominania (forgetting factor). Źródło: [Ljung, 1999; Åström i Wittenmark, 1995]. Uwagi:
- **Identyfikowalność [T].** Przy $\omega_e=0$ człony $\omega_e i_q$ i $\omega_e\psi_f$ znikają, więc $\psi_f$ i $L_q$ nie są identyfikowalne. Przy $i_d$ stałym nie jest identyfikowalne $L_d$. Pobudzenie wymaga zmian prądu i prędkości.
- **Szum [U].** Różniczka prądu wzmacnia szum; zalecany jest filtr dolnoprzepustowy lub podejście z całkowaniem.
- **Napięcie.** Należy znać rzeczywiste napięcie na zaciskach (z uwzględnieniem martwego czasu), co nie jest mierzone bezpośrednio.

**Rozszerzony filtr Kalmana (EKF).** Stan rozszerzony $\mathbf{z}=[i_d,i_q,R_s,L_d,L_q,\psi_f]^T$ (parametry jako stałe w modelu błądzenia losowego). Model nieliniowy (z dzieleniem przez $L$):

$$
\dot{\mathbf{z}}=\mathbf{f}(\mathbf{z},\mathbf{u},\omega_e)=\begin{bmatrix}\dfrac{v_d-R_si_d+\omega_eL_qi_q}{L_d}\\[6pt]\dfrac{v_q-R_si_q-\omega_eL_di_d-\omega_e\psi_f}{L_q}\\0\\0\\0\\0\end{bmatrix}.
$$

Algorytm EKF [Kalman, 1960; Bolognani, Tubiana i Zigliotto, 2003]:
- Predykcja: $\hat{\mathbf{z}}^-_{k}=\hat{\mathbf{z}}_{k-1}+T_s\mathbf{f}(\hat{\mathbf{z}}_{k-1},\mathbf{u}_{k-1},\omega)$, $\mathbf{P}^-_k=\mathbf{F}_k\mathbf{P}_{k-1}\mathbf{F}_k^T+\mathbf{Q}_w$, gdzie $\mathbf{F}_k=\mathbf{I}+T_s\,\partial\mathbf{f}/\partial\mathbf{z}$.
- Korekcja: $\mathbf{K}_k=\mathbf{P}^-_k\mathbf{H}^T(\mathbf{H}\mathbf{P}^-_k\mathbf{H}^T+\mathbf{R}_v)^{-1}$, $\hat{\mathbf{z}}_k=\hat{\mathbf{z}}^-_k+\mathbf{K}_k(\mathbf{y}_k-\mathbf{H}\hat{\mathbf{z}}^-_k)$, $\mathbf{P}_k=(\mathbf{I}-\mathbf{K}_k\mathbf{H})\mathbf{P}^-_k$, z $\mathbf{H}=[\mathbf{I}_2\;\mathbf{0}]$ i $\mathbf{y}_k=[i_d,i_q]^T$.

**Uwagi.** EKF wymaga strojenia $\mathbf{Q}_w$ i $\mathbf{R}_v$ (niepewność parametrów), może mieć słabą obserwowalność parametrów przy stałym punkcie pracy. Macierze kowariancji są jednym z głównych źródeł niestabilności w praktyce. Przy projektowaniu MPC warto estymować tylko $\psi_f$ i $R_s$, a $L_d,L_q$ z testów offline [P].

### 11.7 Wpływ niedokładności parametrów na CCS-MPC: podsumowanie

| Parametr | Główny efekt w CCS-MPC | Typ błędu | Mitigacja |
|---|---|---|---|
| $R_s$ | błąd stanu ustalonego $\propto$ prąd | względny | identyfikacja online, całkowanie |
| $L_d,L_q$ | błąd stanu ustalonego, zmiana $\mathbf{\Gamma}$ | względny | test offline, RLS |
| $\psi_f$ | błąd $i_q$ $\propto\omega_e/R_s$ | absolutny (w V) | identyfikacja SEM, całkowanie |
| $J$ | strojenie PI, predykcja $\omega$ | względny | wybieg, regresja |
| $B$ | błąd prędkości przy obciążeniu | względny | stan ustalony |
| $p$ | błąd kąta i skali momentu | strukturalny | pomiar, kalibracja enkodera |

---

## 12. Literatura naukowa i źródła

**Zastrzeżenie.** Poniższe pozycje zostały dobrane na podstawie wiedzy o literaturze; ich dokładne dane (zwłaszcza strony i numery) należy zweryfikować w bazie wydawcy. DOI podaję tylko tam, gdzie jestem względnie pewny. Pozycje oznaczone „[sprawdź]" wymagają weryfikacji danych.

### 12.1 Książki i podręczniki

1. **Camacho, E.F., Bordons, C.** (2007). *Model Predictive Control*, 2nd ed. Springer (Advanced Textbooks in Control and Signal Processing). ISBN 978-1-85233-694-3. — Podstawy MPC, sformułowanie QP, stabilność (sekcje 3–5).
2. **Rawlings, J.B., Mayne, D.Q., Diehl, M.** (2017). *Model Predictive Control: Theory, Computation, and Design*, 2nd ed. Nob Hill Publishing. — Teoria, obliczenia i stabilność MPC (sekcje 3–4, 6).
3. **Rodríguez, J., Cortés, P.** (2012). *Predictive Control of Power Converters and Electrical Drives*. Wiley-IEEE Press. — Predykcyjne sterowanie napędami i falownikami; najbliższe tematowi (sekcje 3, 5, 9).
4. **Krause, P.C., Wasynczuk, O., Sudhoff, S.D., Pekarek, S.D.** (2013). *Analysis of Electric Machinery and Drive Systems*, 3rd ed. Wiley-IEEE Press. — Modelowanie maszyn i transformacje (sekcja 1).
5. **Holmes, D.G., Lipo, T.A.** (2003). *Pulse Width Modulation for Power Converters: Principles and Practice*. Wiley-IEEE Press. — PWM, SVPWM, obszar napięć (sekcja 6.2).
6. **Bose, B.K.** (2002). *Modern Power Electronics and AC Drives*. Prentice Hall. — Napędy AC, FOC, PMSM (sekcje 1, 11).
7. **Vas, P.** (1998). *Sensorless Vector and Direct Torque Control*. Oxford University Press. — Sterowanie wektorowe i obserwatory (sekcje 8, 11).
8. **Ljung, L.** (1999). *System Identification: Theory for the User*, 2nd ed. Prentice Hall. — Identyfikacja, RLS (sekcja 11.6).
9. **Åström, K.J., Wittenmark, B.** (1997). *Computer-Controlled Systems: Theory and Design*, 3rd ed. Prentice Hall. — Dyskretyzacja, opóźnienia (sekcja 9).
10. **Franklin, G.F., Powell, J.D., Workman, M.L.** (1998). *Digital Control of Dynamic Systems*, 3rd ed. Addison-Wesley. — Dyskretyzacja, ZOH (sekcja 9).
11. **Borrelli, F., Bemporad, A., Morari, M.** (2017). *Predictive Control for Linear and Hybrid Systems*. Cambridge University Press. — Optymalizacja w MPC, QP, explicit MPC.
12. **Boyd, S., Vandenberghe, L.** (2004). *Convex Optimization*. Cambridge University Press. — Warunki KKT, QP (sekcja 4.4).
13. **Nocedal, J., Wright, S.J.** (2006). *Numerical Optimization*, 2nd ed. Springer. — Metody optymalizacji, podobszar zaufania (sekcja 7.5).
14. **Pontryagin, L.S., Boltyanskii, V.G., Gamkrelidze, R.V., Mishchenko, E.F.** (1962). *The Mathematical Theory of Optimal Processes*. Interscience. — PMP (sekcja 4.5).
15. **Kirk, D.E.** (1970). *Optimal Control Theory: An Introduction*. Prentice Hall. — PMP, LQ (sekcja 4.5).
16. **Haykin, S.** (2002). *Adaptive Filter Theory*, 4th ed. Prentice Hall. — RLS, filtry adaptacyjne (sekcja 11.6).

### 12.2 Artykuły recenzowane

17. **Holtz, J.** (1994). Pulsewidth modulation for electronic power conversion. *Proceedings of the IEEE*, 82(8), 1194–1214. DOI: 10.1109/5.301684. — Przegląd PWM; podstawa sekcji 6.2 i 8.

18. **Kouro, S., Cortés, P., Vargas, R., Ammann, U., Rodríguez, J.** (2009). Model predictive control—A simple and powerful method to control power converters. *IEEE Transactions on Industrial Electronics*, 56(6), 1826–1838. DOI: 10.1109/TIE.2008.2008349. — Przegląd MPC w energoelektronice.

19. **Cortés, P., Kazmierkowski, M.P., Kennel, R.M., Quevedo, D.E., Rodríguez, J.** (2008). Predictive control in power electronics and drives. *IEEE Transactions on Industrial Electronics*, 55(12), 4312–4324. — Przegląd predykcyjnego sterowania napędami (sekcje 3, 5).

20. **Rodríguez, J., Kazmierkowski, M.P., Espinoza, J.R., Zanchetta, P., Abu-Rub, H., Young, H.A., Rojas, C.A.** (2013). State of the art of finite control set model predictive control in power electronics. *IEEE Transactions on Industrial Informatics*, 9(2), 1003–1016. DOI: 10.1109/TII.2012.2221469. — Przegląd FCS-MPC; porównanie z CCS (sekcja 3).

21. **Bolognani, S., Bolognani, S., Peretti, L., Zigliotto, M.** (2009). Design and implementation of model predictive control for electrical motor drives. *IEEE Transactions on Industrial Electronics*, 56(6), 1925–1936. — Projekt i implementacja MPC w napędach, w tym realizacja na mikrokontrolerze (sekcje 9–10). [sprawdź DOI]

22. **Preindl, M., Bolognani, S.** (2013). Model predictive direct speed control with finite control set of PMSM drive systems. *IEEE Transactions on Industrial Informatics*, 9(2), 1007–1015. — MPC dla PMSM, sterowanie prędkością (sekcja 8). [sprawdź tom i numer]

23. **Preindl, M., Bolognani, S.** (2013). Model predictive direct torque control with finite control set for PMSM drive systems, Part 1: Maximum torque per ampere operation. *IEEE Transactions on Industrial Informatics*, 9(4). — MTPA w MPC (sekcja 8.1). [sprawdź tom, numer i stronę]

24. **Morel, F., Lin-Shi, X., Retif, J.-M., Allard, B., Buttay, C.** (2009). A comparative study of predictive current control schemes for a permanent-magnet synchronous machine drive. *IEEE Transactions on Industrial Electronics*, 56(7), 2715–2728. — Porównanie predykcyjnych schematów prądowych dla PMSM (sekcje 7.4, 7.6). [sprawdź]

25. **Mariéthoz, S., Domahidi, A., Morari, M.** (2009). High-bandwidth explicit model predictive control of electrical drives. *IEEE Transactions on Industry Applications*, 45(6). — Explicit MPC dla napędów (sekcja 4.6, 10). [sprawdź strony]

26. **Morimoto, S., Sanada, M., Takeda, Y.** (1994). Wide-speed operation of interior permanent magnet synchronous motors with high-performance current regulator. *IEEE Transactions on Industry Applications*, 30(4), 920–926. — Osłabianie strumienia i MTPA dla IPMSM (sekcje 1.3, 6.3, 8.1). [sprawdź]

27. **Bolognani, S., Tubiana, L., Zigliotto, M.** (2003). Extended Kalman filter tuning in sensorless PMSM drives. *IEEE Transactions on Industry Applications*, 39(6), 1741–1747. — EKF w PMSM, strojenie (sekcja 11.6). [sprawdź]

28. **Vázquez, S., Leon, J.I., Franquelo, L.G., Rodríguez, J., Young, H.A., Marquez, A., Zanchetta, P.** (2014). Model predictive control: A review of its applications in power electronics. *IEEE Industrial Electronics Magazine*, 8(1), 16–31. DOI: 10.1109/MIE.2013.2290138. — Przegląd zastosowań MPC [sprawdź autorów].

29. **Mayne, D.Q., Rawlings, J.B., Rao, C.V., Scokaert, P.O.M.** (2000). Constrained model predictive control: Stability and optimality. *Automatica*, 36(6), 789–814. DOI: 10.1016/S0005-1098(99)00214-9. — Stabilność MPC (sekcja 4.3).

30. **Bemporad, A., Morari, M.** (1999). Control of systems integrating logic, dynamics, and constraints. *Automatica*, 35(3), 407–427. DOI: 10.1016/S0005-1098(98)00178-2. — Podstawy MPC z ograniczeniami.

31. **Morari, M., Lee, J.H.** (1999). Model predictive control: Past, present and future. *Computers & Chemical Engineering*, 23(4–5), 667–682. DOI: 10.1016/S0098-1354(98)00301-9. — Przegląd historii MPC.

32. **Bemporad, A., Morari, M., Dua, V., Pistikopoulos, E.N.** (2002). The explicit linear quadratic regulator for constrained systems. *Automatica*, 38(1), 3–20. — Explicit MPC (sekcja 4.6). [sprawdź]

33. **Ferreau, H.J., Kirches, C., Potschka, A., Bock, H.G., Diehl, M.** (2014). qpOASES: a parametric active-set algorithm for quadratic programming. *Mathematical Programming Computation*, 6(4), 327–363. — Solver QP (sekcja 10.4). [sprawdź DOI]

34. **Stellato, B., Banjac, G., Goulart, P., Bemporad, A., Boyd, S.** (2020). OSQP: an operator splitting solver for quadratic programs. *Mathematical Programming Computation*, 12, 637–672. — Solver QP (sekcja 10.4). [sprawdź]

35. **Kalman, R.E.** (1960). A new approach to linear filtering and prediction problems. *Journal of Basic Engineering*, 82(1), 35–45. DOI: 10.1115/1.3662552. — Filtr Kalmana (sekcja 11.6).

36. **Park, R.H.** (1929). Two-reaction theory of synchronous machines—generalized method of analysis, Part I. *AIEE Transactions*, 48(3), 716–727. — Transformacja Parka (sekcja 1).

### 12.3 Normy i dokumentacja

37. **IEEE Std 115-2019.** *IEEE Guide for Test Procedures for Synchronous Machines*. — Procedury testowe maszyn synchronicznych (sekcja 11). [sprawdź wersję]

38. **IEC 60034-4** (seria). *Rotating electrical machines – Part 4: Methods for determining synchronous machine quantities from tests*. — Testy parametrów maszyn synchronicznych (sekcja 11).

39. **STMicroelectronics.** *RM0440: STM32G4 series advanced Arm-based 32-bit MCUs – Reference manual*. — Architektura, FPU, CORDIC, HRTIM, ADC (sekcja 10).

### 12.4 Uwagi o brakujących pozycjach

- **Publikacje „Abu-Ali i współautorzy" o CCS-MPC.** Nie jestem w stanie zweryfikować ich tytułów ani danych bibliograficznych. Należy przeszukać IEEE Xplore hasłami „continuous control set model predictive control PMSM" oraz „CCS-MPC permanent magnet synchronous motor". Możliwe, że chodzi o prace z grupy Abu-Rub; takie założenie wymaga potwierdzenia.
- **Terminologia CCS-MPC w literaturze.** Termin „CCS-MPC" dla PMSM nie jest tak ustabilizowany jak FCS-MPC. Wiele prac opisuje te same idee jako „predictive current control", „explicit MPC" lub „deadbeat control". W pracy magisterskiej warto to wyjaśnić.

---

## 13. Zestawienia

### 13.1 Zestawienie wariantów CCS-MPC

| Wariant | Horyzont $N$ | Ograniczenia | Struktura | Model | Rozwiązanie | Zalety | Ograniczenia | Realność na G4 @ 20 kHz |
|---|---|---|---|---|---|---|---|---|
| W1 | 1 | brak / rzut | prądy | liniowy | zamknięte (7.3) | najtańszy, analityczny | brak optymalności wielokrokowej, ograniczenia rzutem | tak |
| W2 | 1 | brak / rzut | prądy | liniowy | zamknięte (7.2) | wygładzenie sterowania | kompromis szybkości | tak (najlepszy) |
| W3 | 2–5 | brak | prądy | liniowy | zamknięte (5.5) | preview referencji | inwersja, brak ograniczeń | warunkowo |
| W4 | 2–3 | pełne (6.1) | prądy | liniowy | QP | obsługa ograniczeń, FW | zmienny czas | warunkowo, mierzyć |
| W5 | 1–3 | jak W1/W4 | prądy + PI | liniowy | jak W1/W4 + PI | przemysłowo znany | dwa zestawy strojenia | tak |
| W6 | 10+ | pełne | prądy + prędkość | nieliniowy | SQP | teoretycznie pełny | zbyt kosztowny | nie |
| W7 | 1–3 (wew.) + 10+ (zew., niska f) | pełne | hierarchiczne | mieszany | QP | balans | złożoność | tak (przy 1–2 kHz zewnętrznie) |

### 13.2 Wymagania sprzętowe i obliczeniowe

| Element | Wymaganie minimalne | Zalecane (G4) |
|---|---|---|
| Procesor | Cortex-M4F, 170 MHz | STM32G4 z FPU (np. z rodziny G431/G474) |
| Pamięć programu | kilkadziesiąt kB | do 128 kB i więcej (zależnie od modelu) |
| RAM | kilka kB (macierze małe) | >16 kB |
| Dokładność | `float32` | `float32`, skalowanie per-unit |
| Przetwornik ADC | 2 kanały prądu, synchronizacja z PWM | ADC z wyzwalaniem timerem, DMA |
| PWM | timer z centrum okresu | HRTIM (wysoka rozdzielczość) |
| Estymacja kąta | enkoder lub obserwator | enkoder absolutny lub EKF |
| Czas cyklu | < 50 µs (20 kHz) | < 40 µs (zapas 20%) |
| Narzędzia pomiarowe | DWT CYCCNT, licznik GPIO | analizator stanów/ logika |

### 13.3 Rekomendacja wariantu CCS-MPC dla STM32G4

**Rekomendacja projektowa [P]:**

1. **Pętla prądowa (20 kHz):** CCS-MPC **W2** — jednokrokowy, z karą za zmianę napięcia i kompensacją opóźnienia jednego okresu (wzór 7.2), z rzutem na sześciokąt napięciowy (6.1) i z rzutem prądu na elipsę (6.2/6.3) w razie potrzeby.
   - Uzasadnienie: najmniejszy koszt obliczeń, analityczne rozwiązanie, łatwa weryfikacja, wystarczający dla większości zastosowań z regulacją prądów.
   - Dodatek: obserwator zakłócenia (stan $\mathbf{d}$) dla eliminacji stałego błędu.
2. **Pętla prędkości (1–2 kHz):** PI z anti-windup i ograniczeniem $i_q^*$ (W5).
   - Uzasadnienie: skala czasowa mechaniki; PI jest tanie i przewidywalne.
3. **Dla IPMSM z osłabianiem strumienia:** wariant **W4** z $N_c=1$–2 lub W2 z analitycznym rzutem na elipsę, z generatorem $i_d^*$ opartym na (6.2).
4. **Rozszerzenie (opcjonalnie):** W3 z $N=2$–3 (bez ograniczeń) jako wariant porównawczy; W7 jako rozwinięcie przy dobrze działającym W2/W5.
5. **Warunek przejścia do W4:** pomiar najgorszego czasu cyklu poniżej 70% budżetu i potwierdzenie, że częste przekroczenia ograniczeń wymagają jawnej optymalizacji.

**Ograniczenia rekomendacji [U].** Rekomendacja zakłada: dobre wyznaczenie $\psi_f$, $L_q$, $L_d$, $R_s$ (sekcja 11), poprawną estymację $\theta_e$ i kompensację martwego czasu. Bez nich żaden wariant nie będzie osiągał przewidywanej jakości.

### 13.4 Porównanie CCS-MPC i klasycznego FOC (zestawienie)

| Kryterium | FOC z PI (d-q) | CCS-MPC (W2/W4) |
|---|---|---|
| Zasada działania | PI w osiach dq + kompensacja sprzężeń | minimalizacja kosztu na horyzoncie z modelem |
| Dynamika prądowa | dobra, zależna od strojenia i opóźnienia | porównywalna lub lepsza (przy dobrym modelu) |
| Sprzężenia d-q | kompensacja feedforward | uwzględnione w modelu |
| Ograniczenia | anti-windup, saturacja | jawne (QP), koordynowane |
| Odporność na błędy parametrów | zależna od strojenia; całka kompensuje | wrażliwa bez całkowania (9.4) |
| Złożoność obliczeniowa | bardzo niska | niska (W2) do wysokiej (W4) |
| Strojenie | 2–4 parametry PI na oś | wagi $\mathbf{Q},\mathbf{W},\mathbf{W}_\Delta$ + model |
| Wymagania sprzętowe | minimalne | te same, z większym zapasem CPU |
| Implementacja na STM32 | dojrzała, wiele przykładów | wymaga pracy nad numeryką i diagnostyką |

**Kiedy CCS-MPC daje przewagę [T/P].**
- Silne ograniczenia napięciowe i prądowe, osłabianie strumienia, praca blisko granicy napięcia (IPMSM).
- Sprzężenia d-q o istotnym wpływie (duża saliencja, wysoka prędkość, $\omega_eT_s$ duże).
- Wymóg jawnego uwzględnienia ograniczeń przy zachowaniu optymalności.
- Chęć bezpośredniego wykorzystania znanej referencji (preview) w horyzoncie.

**Kiedy nie daje istotnych korzyści [P].**
- SPMSM, niskie i średnie prędkości, brak wymagań dotyczących ograniczeń — FOC z PI i dobrym decouplingiem osiąga podobną dynamikę.
- Brak dokładnej identyfikacji parametrów: przewaga MPC zanika, a wrażliwość rośnie.
- Ograniczony budżet obliczeniowy lub konieczność krótkiego czasu wdrożenia.

Uwaga: jednokrokowe CCS-MPC bez całkowania (W1/W2) jest w istocie liniowym regulatorem stanu z członem wyprzedzającym, więc jego przewaga nad dobrze strojonym PI z decouplingiem jest ograniczona do obszaru ograniczeń i do lepszego uwzględnienia opóźnienia [T].

---

## 14. Zagadnienia wymagające pogłębienia przed implementacją

1. **Weryfikacja stabilności** pętli prądowej z opóźnieniem jednego okresu i z błędami parametrów (metody częstotliwościowe i analiza błędu wzmocnienia).
2. **Projekt obserwatora zakłócenia** (offset-free MPC): wybór modelu zakłócenia, wzmocnień i jego interakcji z ograniczeniami.
3. **Identyfikacja online** $\psi_f$ i $R_s$: warunki pobudzenia, filtrowanie różniczki, stabilność RLS/EKF.
4. **Kompensacja martwego czasu i napięcia przewodzenia** w modelu predykcji (dokładny model falownika).
5. **Estymacja kąta $\theta_e$** w zakresie niskich prędkości i obserwator (PLL/EKF) z opóźnieniem.
6. **Strategia osłabiania strumienia** dla IPMSM: interakcja z ograniczeniem sześciokątnym, histereza, przejścia.
7. **Analiza czasu najgorszego przypadku** dla QP (liczba iteracji, zachowanie solvera, warm-start).
8. **Dobór $T_s$ i $f_{PWM}$** w zależności od prędkości maksymalnej i budżetu CPU.
9. **Modelowanie nasycenia** i zależności $L_d(i_d,i_q)$: model LUT lub adaptacja.
10. **Walidacja eksperymentalna**: protokół pomiarów (przebiegi skokowe, zmiany obciążenia, testy odporności na $\psi_f$ i $R_s$).
11. **Bezpieczeństwo i diagnostyka**: ograniczenia wartości zadanych, wykrywanie rozbieżności predykcji, procedury awaryjne.
12. **Porównanie numeryczne** W2 vs W4 vs FOC na tym samym modelu symulacyjnym (np. z zakłóceniami parametrów i obciążenia), z kryteriami: ITAE, przeregulowanie, pasmo, czas obliczeń.

---

## 15. Najważniejsze publikacje do dalszego studiowania (priorytety)

1. Camacho & Bordons (2007) — fundament teorii MPC.
2. Rodríguez & Cortés (2012) — MPC w napędach i energoelektronice.
3. Rodríguez i in. (2013, IEEE TII) — przegląd FCS-MPC i pojęć pokrewnych.
4. Kouro i in. (2009, IEEE TIE) — przegląd i praktyczne podejście MPC.
5. Bolognani i in. (2009, IEEE TIE) — projekt i implementacja MPC w napędach.
6. Morel i in. (2009, IEEE TIE) — porównanie predykcyjnych schematów prądowych dla PMSM.
7. Preindl & Bolognani (2013) — MPC dla PMSM z ograniczeniami i MTPA.
8. Krause i in. (2013) — modelowanie maszyn (podstawa sekcji 1).
9. Mayne i in. (2000) — stabilność MPC z ograniczeniami.
10. Ljung (1999) i Bolognani i in. (2003) — identyfikacja i EKF w PMSM.

---

**Podsumowanie ścieżki.** Model PMSM (sekcja 1) → model przestrzeni stanów (2) → dyskretyzacja (5.1, 9.1) → teoria MPC i PMP (4) → problem optymalizacji (5.4, 5.5, 4.2) → CCS-MPC prądowy (5, 7) → rozszerzenie o prędkość (8) → warianty i ograniczenia (3, 6) → implementacja na STM32G4 (10) → identyfikacja parametrów (11) → porównanie z FOC (13.4). Najbardziej praktyczną drogą do pracy magisterskiej jest wariant W2 w pętli prądowej, z PI prędkości, dokładną dyskretyzacją i obserwatorem zakłócenia, z późniejszym rozszerzeniem o W4 dla osłabiania strumienia.