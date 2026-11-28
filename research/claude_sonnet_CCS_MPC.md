# Opracowanie: sterowanie PMSM metodą CCS-MPC, od modelu do implementacji na STM32G4

## Uwagi wstępne

**O źródłach.** Nie mam dostępu do baz bibliograficznych w trakcie pisania. Pozycje w rozdziale 12 są prawdziwymi publikacjami, które znam z literatury. Numery stron i DOI podaję z pamięci. Przy kilku pozycjach zaznaczyłem „zweryfikować”, bo nie mam pewności co do szczegółów, a przed wpisaniem do pracy każdy DOI trzeba sprawdzić w Crossref lub IEEE Xplore. Prac Abu-Ali i współautorów nie jestem w stanie zidentyfikować tak pewnie, jak pozostałych. Podaję jedną pozycję z ostrzeżeniem w rozdziale 12.

**Co jest wynikiem teorii, a co decyzją projektową.** W tekście rozdzielam:
- **[T]** – wynik wynikający z teorii (modelu, MPC, optymalizacji),
- **[P]** – decyzja projektowa lub uproszczenie praktyczne,
- **[Przykład]** – liczby ilustracyjne, nie wyniki pomiarów.

Szacunki czasu wykonania na STM32G4 są rzędami wielkości. Należy je zmierzyć (licznik `DWT->CYCCNT`).

---

## 0. Konwencje i oznaczenia (stosowane konsekwentnie)

| Symbol | Znaczenie | Jednostka |
|---|---|---|
| $u_a,u_b,u_c$, $i_a,i_b,i_c$ | napięcia fazowe (względem punktu neutralnego silnika) i prądy fazowe | V, A |
| $u_\alpha,u_\beta$, $i_\alpha,i_\beta$ | składowe w układzie stacjonarnym $\alpha\beta$ | V, A |
| $u_d,u_q$, $i_d,i_q$ | składowe w układzie wirującym z wirnikiem $dq$ | V, A |
| $\theta_m,\ \omega_m$ | położenie i prędkość **mechaniczna** wirnika | rad, rad/s |
| $p$ | liczba par biegunów | – |
| $\theta_e=p\theta_m,\ \omega_e=p\omega_m$ | położenie i prędkość **elektryczna** | rad, rad/s |
| $R,\ L_d,\ L_q,\ \psi_f$ | rezystancja fazy, indukcyjności osi $d$ i $q$, strumień magnesów (skojarzony z fazą, amplituda) | Ω, H, Wb |
| $J,\ B,\ T_L$ | moment bezwładności, współczynnik tarcia lepkiego, moment obciążenia | kg·m², N·m·s/rad, N·m |
| $T_e$ | moment elektromagnetyczny | N·m |
| $U_{dc}$ | napięcie obwodu DC falownika | V |
| $T_s$ | okres próbkowania/PWM, $t_k=kT_s$ | s |

**Transformacje (wybrana konwencja, niezmienna amplitudowo):**
$$
\begin{bmatrix}x_\alpha\\x_\beta\end{bmatrix}=\frac23\begin{bmatrix}1&-\tfrac12&-\tfrac12\\0&\tfrac{\sqrt3}{2}&-\tfrac{\sqrt3}{2}\end{bmatrix}\begin{bmatrix}x_a\\x_b\\x_c\end{bmatrix},\qquad
\begin{bmatrix}x_d\\x_q\end{bmatrix}=\underbrace{\begin{bmatrix}\cos\theta_e&\sin\theta_e\\-\sin\theta_e&\cos\theta_e\end{bmatrix}}_{\mathbf R(-\theta_e)}\begin{bmatrix}x_\alpha\\x_\beta\end{bmatrix}.
$$

Dla układu bez składowej zerowej $i_\beta=(i_b-i_c)/\sqrt3$. Odwrotnie: $x_a=x_\alpha$, $x_b=-\tfrac12x_\alpha+\tfrac{\sqrt3}{2}x_\beta$, $x_c=-\tfrac12x_\alpha-\tfrac{\sqrt3}{2}x_\beta$.

Konsekwencją tej konwencji jest współczynnik $3/2$ w mocy i momencie. Przy transformacji niezmiennej mocowo ($\sqrt{2/3}$) współczynnik byłby inny, a wartości $\psi_f$, $T_e$ w danych katalogowych trzeba zawsze interpretować względem konwencji.

Oś $d$ leży w osi strumienia magnesów, a oś $q$ wyprzedza ją o $90^\circ$ elektrycznych. Konwencja odbiornikowa: prąd dodatni wpływa do silnika. Dolny indeks $k$ oznacza chwilę próbkowania, $\hat{(\cdot)}$ – wartość estymowaną lub parametr modelu (w odróżnieniu od parametru rzeczywistego), a $(\cdot)^*$ – wartość zadaną.

---

## 1. Model matematyczny PMSM

### 1.1 Założenia modelu [T]

1. Trójfazowe uzwojenie symetryczne, w gwiazdę bez przewodu neutralnego (brak składowej zerowej).
2. Sinusoidalny rozkład przepływu i SEM (brak wyższych harmonicznych strumienia, pomijalny moment zębowy).
3. Liniowość magnetyczna (brak nasycenia), $L_d,L_q$ = const.
4. Pominięte straty w żelazie, wypieranie prądu i zmienność temperaturowa $R,\psi_f$.

Założenia 3–4 są w praktyce naruszane. Skutki omawiam w pkt 1.5, 8.5 i w rozdziale 10.

### 1.2 Wyprowadzenie równań napięciowych i strumieniowych

**Krok 1 – równania faz.** Dla każdej fazy $u_x=Ri_x+\dfrac{d\psi_x}{dt}$, $x\in\{a,b,c\}$, gdzie $\psi_x$ jest strumieniem skojarzonym z fazą.

**Krok 2 – wektor przestrzenny.** Niech $\mathbf x_{s}^{s}=x_\alpha+jx_\beta=\tfrac23(x_a+\mathrm a x_b+\mathrm a^2x_c)$, $\mathrm a=e^{j2\pi/3}$. Równanie jest liniowe, więc
$$
\mathbf u_s^s=R\,\mathbf i_s^s+\frac{d\boldsymbol\psi_s^s}{dt}.\tag{1.1}
$$

**Krok 3 – przejście do układu wirnika.** Wektor w układzie wirującym to $\mathbf x^r=e^{-j\theta_e}\mathbf x^s$, czyli $\boldsymbol\psi^s=e^{j\theta_e}\boldsymbol\psi^r$. Różniczkując:
$$
\frac{d\boldsymbol\psi^s}{dt}=e^{j\theta_e}\Big(\frac{d\boldsymbol\psi^r}{dt}+j\omega_e\boldsymbol\psi^r\Big).
$$
Mnożąc (1.1) przez $e^{-j\theta_e}$ i rozdzielając część rzeczywistą i urojoną ($\boldsymbol\psi^r=\psi_d+j\psi_q$):
$$
\boxed{u_d=Ri_d+\frac{d\psi_d}{dt}-\omega_e\psi_q,\qquad u_q=Ri_q+\frac{d\psi_q}{dt}+\omega_e\psi_d}\tag{1.2}
$$

Człony $\mp\omega_e\psi_{q,d}$ to **napięcia rotacji** (sprzężenia krzyżowe osi). Wynikają wyłącznie z obrotu układu odniesienia.

**Krok 4 – strumienie.** Strumień stojana to suma strumienia magnesów (na osi $d$) i strumienia od prądów:
$$
\boxed{\psi_d=L_di_d+\psi_f,\qquad \psi_q=L_qi_q}\tag{1.3}
$$
$L_d,L_q$ to indukcyjności synchroniczne osi $d,q$ w konwencji niezmiennej amplitudowo (zawierają indukcyjność własną i $\tfrac32$ wzajemnej).

Po podstawieniu (1.3) do (1.2) przy stałych parametrach:
$$
u_d=Ri_d+L_d\frac{di_d}{dt}-\omega_eL_qi_q,\qquad
u_q=Ri_q+L_q\frac{di_q}{dt}+\omega_e(L_di_d+\psi_f).\tag{1.4}
$$
Składnik $\omega_e\psi_f$ to SEM rotacji od magnesów (napięcie $q$ proporcjonalne do prędkości).

### 1.3 Moment elektromagnetyczny

**Bilans mocy.** Moc chwilowa pobierana przez uzwojenia (konwencja niezmienna amplitudowo):
$$
p_{in}=\tfrac32(u_di_d+u_qi_q)=\tfrac32R(i_d^2+i_q^2)+\tfrac32\Big(i_d\tfrac{d\psi_d}{dt}+i_q\tfrac{d\psi_q}{dt}\Big)+\tfrac32\omega_e(\psi_di_q-\psi_qi_d).
$$
Pierwszy człon to straty w miedzi, drugi to szybkość zmiany energii pola magnetycznego, a trzeci to moc mechaniczna $P_m=\omega_mT_e$. Zatem, ponieważ $\omega_e=p\omega_m$:
$$
T_e=\frac32p(\psi_di_q-\psi_qi_d)\overset{(1.3)}{=}\boxed{\frac32p\big[\psi_fi_q+(L_d-L_q)i_di_q\big]}\tag{1.5}
$$
Pierwszy składnik to moment synchroniczny (magnesów), $T_{mag}=K_Ti_q$ z $K_T=\tfrac32p\psi_f$. Drugi to moment reluktancyjny, niezerowy tylko przy $L_d\neq L_q$.

### 1.4 SPMSM i IPMSM

| | SPMSM (magnesy powierzchniowe) | IPMSM (magnesy wewnętrzne) |
|---|---|---|
| Szczelina efektywna | prawie stała (przenikalność magnesu $\approx\mu_0$) | zmienna: szeroka w osi $d$ (przez magnes), wąska w osi $q$ |
| Indukcyjności | $L_d\approx L_q=L$ | $L_d<L_q$ (typowo $L_q/L_d=1{,}5\ldots3$) |
| Moment | $T_e=\tfrac32p\psi_fi_q$ (liniowy w $i_q$) | (1.5) – nieliniowy: $i_di_q$ |
| Model $i_{dq}$ | sprzężenia o jednakowych współczynnikach, macierz $\mathbf A$ „rotacyjna” | niesymetryczne współczynniki sprzężeń $L_q/L_d$, $L_d/L_q$ |
| Strategia $i_d^*$ | zazwyczaj $i_d^*=0$ (poniżej prędkości bazowej) | MTPA: $i_d^*\neq0$ (ujemny) |
| Nasycenie | małe, zwykle model liniowy wystarcza | silne (także nasycenie krzyżowe $\psi_d(i_d,i_q)$, $\psi_q(i_d,i_q)$) |

**MTPA dla IPMSM (wyprowadzenie).** Maksymalizujemy $T_e$ przy stałym module prądu $i_d^2+i_q^2=I^2$. Warunki Lagrange’a z $\Delta L=L_d-L_q<0$:
$$\Delta L\,i_q=2\lambda i_d,\qquad \psi_f+\Delta L\,i_d=2\lambda i_q.$$
Eliminacja $\lambda$ daje $\Delta L\,i_d^2+\psi_fi_d-\Delta L\,i_q^2=0$, czyli
$$
i_d=\frac{\psi_f-\sqrt{\psi_f^2+4(L_q-L_d)^2i_q^2}}{2(L_q-L_d)}.\tag{1.6}
$$
Wybrano gałąź ujemną $i_d$ (dla $i_q\to0$ wynik $i_d\to0$). Moment reluktancyjny „dodaje się” do synchronicznego, gdy $i_d<0$, a $L_d<L_q$.

**Nasycenie [P].** Gdy $L_{d,q}$ zależą od prądów, poprawny model to $\psi_{d,q}(i_d,i_q)$ (mapy), a w (1.2) pochodne strumieni rozwijają się przez indukcyjności różnicowe: $\dot\psi_d=L_{dd}\dot i_d+L_{dq}\dot i_q$ itd., gdzie $L_{dd}=\partial\psi_d/\partial i_d$ itp. Tu wprowadza to dodatkowe sprzężenie. Do MPC zwykle używa się $\hat L_{d,q}(i_d,i_q)$ z tablic (look-up, lub wielomianu niskiego rzędu) i traktuje je jako parametr „zamrożony” w każdym kroku.

### 1.5 Równanie mechaniczne

$$
J\frac{d\omega_m}{dt}=T_e-T_L-B\omega_m,\qquad \frac{d\theta_m}{dt}=\omega_m,\qquad \omega_e=p\omega_m,\ \theta_e=p\theta_m.\tag{1.7}
$$
$T_L$ to moment obciążenia (nieznany, zwykle estymowany). Dokładniejszy model tarcia: $-B\omega_m-T_c\,\mathrm{sgn}(\omega_m)$ (człon Coulomba $T_c$). Dla sterowania prądami wystarcza stała $T_L$ w horyzoncie.

### 1.6 Postacie zapisu modelu

#### (a) Postać równań różniczkowych

Z (1.4) rozwiązujemy względem pochodnych prądów:
$$
\frac{di_d}{dt}=-\frac{R}{L_d}i_d+\frac{L_q}{L_d}\omega_ei_q+\frac{u_d}{L_d},\qquad
\frac{di_q}{dt}=-\frac{R}{L_q}i_q-\frac{L_d}{L_q}\omega_ei_d-\frac{\psi_f}{L_q}\omega_e+\frac{u_q}{L_q}.\tag{1.8}
$$

#### (b) Model elektryczny: $\mathbf x=[i_d,\ i_q]^T$, $\mathbf u=[u_d,\ u_q]^T$

Niech $\mathbf L=\mathrm{diag}(L_d,L_q)$, $\mathbf J_0=\begin{bmatrix}0&1\\-1&0\end{bmatrix}$ i $\boldsymbol\psi_{PM}=[\psi_f,0]^T$. Równanie (1.2) w postaci wektorowej: $\mathbf L\dot{\mathbf x}=\mathbf u-R\mathbf x+\omega_e\mathbf J_0(\mathbf L\mathbf x+\boldsymbol\psi_{PM})$. Stąd
$$
\dot{\mathbf x}=\mathbf A(\omega_e)\mathbf x+\mathbf B\mathbf u+\mathbf d(\omega_e),\tag{1.9}
$$
$$
\mathbf A(\omega_e)=\begin{bmatrix}-\frac{R}{L_d}&\omega_e\frac{L_q}{L_d}\\-\omega_e\frac{L_d}{L_q}&-\frac{R}{L_q}\end{bmatrix},\quad
\mathbf B=\begin{bmatrix}\frac1{L_d}&0\\0&\frac1{L_q}\end{bmatrix},\quad
\mathbf d=\begin{bmatrix}0\\-\frac{\omega_e\psi_f}{L_q}\end{bmatrix}.
$$
Sprawdzenie: $\mathbf L^{-1}\mathbf J_0\mathbf L$ ma elementy $(1,2)=L_q/L_d$, $(2,1)=-L_d/L_q$. ✔

**Interpretacja.** Przy zamrożonej prędkości $\omega_e$ model jest liniowym, afinicznym układem z członem swobodnym zależnym od prędkości. Prędkość jest **parametrem zmiennym wolno** (LPV/LTV). Wartości własne $\mathbf A$ dla SPMSM wynoszą $-R/L\pm j\omega_e$, czyli prąd w osiach $dq$ „obraca się” z prędkością $\omega_e$ i tłumi się stałą $L/R$.

Dla SPMSM ($L_d=L_q=L$) macierz upraszcza się do $\mathbf A=-\tfrac RL\mathbf I+\omega_e\mathbf J_0$.

#### (c) Model elektromechaniczny: $\mathbf x=[i_d,\ i_q,\ \omega_m]^T$

$$
\dot x_1=-\tfrac{R}{L_d}x_1+\tfrac{L_q}{L_d}p\,x_3x_2+\tfrac{u_d}{L_d},\quad
\dot x_2=-\tfrac{R}{L_q}x_2-\tfrac{L_d}{L_q}p\,x_3x_1-\tfrac{p\psi_f}{L_q}x_3+\tfrac{u_q}{L_q},
$$
$$
\dot x_3=\tfrac1J\Big[\tfrac32p\big(\psi_fx_2+(L_d-L_q)x_1x_2\big)-Bx_3-T_L\Big].\tag{1.10}
$$
Model jest **nieliniowy (dwuliniowy)**: iloczyny $x_3x_1$, $x_3x_2$, $x_1x_2$. Dla SPMSM zostają tylko iloczyny $\omega_mi_{d,q}$.

**Linearyzacja** w punkcie pracy $(\mathbf x_0,\mathbf u_0)$, $\omega_0=x_{3,0}$ (SPMSM, $K_T=\tfrac32p\psi_f$):
$$
\mathbf A_{lin}=\begin{bmatrix}-\frac RL&p\omega_0&p\,i_{q0}\\-p\omega_0&-\frac RL&-p\,i_{d0}-\frac{p\psi_f}{L}\\0&\frac{K_T}{J}&-\frac BJ\end{bmatrix},\quad
\mathbf B_{lin}=\begin{bmatrix}\frac1L&0\\0&\frac1L\\0&0\end{bmatrix}.
$$
Wektor $\mathbf d_{lin}$ zawiera $-T_L/J$ w ostatniej składowej.

**Uwaga o rozdzieleniu skal czasu [T].** Macierz ma stałe czasowe elektryczne ($L/R\sim$ ms, $1/\omega_e$) i mechaniczne ($J/B$, $J\omega/T$, rzędu dziesiątek–setek ms). Stosunek często przekracza $10^2$. Układ jest **sztywny** (stiff), co ma konsekwencje dla horyzontu i wag w MPC (rozdz. 4).

#### (d) Rozszerzenia

- **Z położeniem**: $\mathbf x=[i_d,i_q,\omega_m,\theta_m]^T$ z $\dot\theta_m=\omega_m$. W układzie $dq$ położenie nie wchodzi do równań prądów (kąt występuje tylko w transformacjach), więc rozszerzenie dodaje czysty integrator. Jest potrzebne do regulacji położenia.
- **Z momentem obciążenia**: $\mathbf x=[i_d,i_q,\omega_m,T_L]^T$, $\dot T_L=0$ (model zakłóceń). Służy do obserwatora i do kompensacji (offset-free MPC).
- **Model stacjonarny** $\mathbf x=[i_\alpha,i_\beta]^T$: dla SPMSM $\mathbf u_{\alpha\beta}=R\mathbf i_{\alpha\beta}+L\dot{\mathbf i}_{\alpha\beta}+\omega_e\psi_f[-\sin\theta_e,\ \cos\theta_e]^T$. Macierz $\mathbf A$ jest stała, lecz SEM zależy od kąta (nieliniowość w położeniu). Model jest wygodny dla FCS-MPC, w CCS-MPC rzadziej.

#### (e) Postać dyskretna – wynik ogólny (szczegóły w rozdz. 8)

Przy przyjęciu stałego $\mathbf u$ i $\omega_e$ na $[kT_s,(k+1)T_s)$ (ZOH):
$$
\mathbf x_{k+1}=\boldsymbol\Phi\,\mathbf x_k+\boldsymbol\Gamma\,\mathbf u_k+\mathbf g_k,\quad
\boldsymbol\Phi=e^{\mathbf AT_s},\ \boldsymbol\Gamma=\mathbf A^{-1}(\boldsymbol\Phi-\mathbf I)\mathbf B,\ \mathbf g_k=\mathbf A^{-1}(\boldsymbol\Phi-\mathbf I)\mathbf d.\tag{1.11}
$$

### 1.7 Zalety i ograniczenia reprezentacji w kontekście MPC

| Reprezentacja | Zalety | Ograniczenia |
|---|---|---|
| $[i_d,i_q]$, $\omega_e$ parametrem | liniowa (LTV) → QP jest wypukłe; łatwe do dyskretyzacji dokładnej; małe wymiary; skale czasu zbliżone (ms) | wymaga pomiaru/estymaty $\omega_e$ i aktualizacji $\boldsymbol\Phi$; ignoruje dynamikę mechaniczną i zmianę $\omega_e$ w horyzoncie |
| $[i_d,i_q,\omega_m]$ | jeden problem dla prądów i prędkości; można uwzględnić $T_e$ i $T_L$ | nieliniowy (bilinearny) → QP wymaga linearyzacji; sztywność numeryczna; słaba wrażliwość prędkości na $\mathbf u$ w krótkim horyzoncie (przykład w rozdz. 4); wymaga $J,B,T_L$ |
| $+\theta_m$ | regulacja położenia | kolejny wolny biegun w $0$; konieczność rozdziału skal |
| $+T_L$ (zakłócenie) | offset-free MPC, kompensacja momentu | wymaga obserwowalności i strojenia obserwatora |
| $[i_\alpha,i_\beta]$ | bez transformacji w modelu; naturalne dla FCS | zależność od kąta → LTV szybkozmienne, mniej korzystne dla analitycznego CCS |

---

## 2. Rodzaje i warianty CCS-MPC dla PMSM

### 2.1 Idea CCS-MPC i różnica względem FCS-MPC

- **FCS-MPC** (Finite Control Set): zbiór dopuszczalnych sterowań jest skończony: 7 wektorów napięciowych falownika dwupoziomowego ($\mathbf u\in\{\mathbf u_0,\dots,\mathbf u_7\}$, z czego dwa zerowe). Zadanie to optymalizacja **kombinatoryczna** (całkowitoliczbowa), zwykle przez enumerację. Nie ma modulatora; częstotliwość przełączeń jest zmienna, widmo prądu rozproszone.
- **CCS-MPC** (Continuous Control Set): sterowanie $\mathbf u\in\mathbb R^2$ (lub $\mathbb R^3$) jest zmienną ciągłą. Optymalne napięcie jest realizowane **modulatorem** (SVPWM) przy stałej częstotliwości przełączeń. Zadanie to optymalizacja ciągła, w przypadku liniowego modelu i kwadratowego kosztu – **QP wypukłe** (lub rozwiązanie analityczne).

Kluczowa różnica: w CCS-MPC „aktuator” (falownik z PWM) jest modelowany jako idealny wzmacniacz napięciowy z ograniczeniem na obszar osiągalny, a nie jako element dyskretny. Dlatego CCS-MPC ma stałą częstotliwość przełączeń i dobrą jakość widma, kosztem modulatora i brakiem jawnego wykorzystania struktury dyskretnej (por. Rodríguez & Cortés 2012; Karamanakos i in. 2020).

### 2.2 Wspólny formalizm predykcji

Dla modelu (1.11) (z $\mathbf g$ zamrożonym) z rozwinięciem rekurencji:
$$
\mathbf x_{k+i}=\boldsymbol\Phi^i\mathbf x_k+\sum_{j=0}^{i-1}\boldsymbol\Phi^{i-1-j}\big(\boldsymbol\Gamma\mathbf u_{k+j}+\mathbf g\big),\quad i=1..N_p.
$$
W postaci skumulowanej, $\mathbf X=[\mathbf x_{k+1}^T,\dots,\mathbf x_{k+N_p}^T]^T$, $\mathbf U=[\mathbf u_k^T,\dots,\mathbf u_{k+N_c-1}^T]^T$ (dla $j\ge N_c$ przyjmuje się $\mathbf u_{k+j}=\mathbf u_{k+N_c-1}$ lub $\Delta\mathbf u=0$):
$$
\mathbf X=\boldsymbol{\mathcal F}\mathbf x_k+\boldsymbol{\mathcal G}\mathbf U+\boldsymbol{\mathcal G}_g\mathbf g,\quad
\boldsymbol{\mathcal F}=\begin{bmatrix}\boldsymbol\Phi\\\vdots\\\boldsymbol\Phi^{N_p}\end{bmatrix},\
\boldsymbol{\mathcal G}=\begin{bmatrix}\boldsymbol\Gamma&0&\cdots\\\boldsymbol\Phi\boldsymbol\Gamma&\boldsymbol\Gamma&\\\vdots&&\ddots\end{bmatrix},\tag{2.1}
$$
a $\boldsymbol{\mathcal G}_g$ ma w $i$-tym bloku sumę $\sum_{m=0}^{i-1}\boldsymbol\Phi^m$.

**Wspólna funkcja kosztu (kwadratowa):**
$$
J=\sum_{i=1}^{N_p}\|\mathbf x_{k+i}-\mathbf x^*\|_{\mathbf Q}^2+\sum_{j=0}^{N_c-1}\|\mathbf u_{k+j}-\mathbf u_s\|_{\mathbf R}^2\ (\text{lub }\|\Delta\mathbf u_{k+j}\|^2_{\mathbf S}),\qquad \|\mathbf z\|^2_{\mathbf M}=\mathbf z^T\mathbf M\mathbf z.\tag{2.2}
$$
Rola $\mathbf u_s$ (napięcie stanu ustalonego) jest wyjaśniona w rozdz. 3 i 6.

### 2.3 Warianty

Warianty nie są rozłączne. Opisują **różne osie wyboru**:
- (i) długość horyzontu ($N_p=1$ vs $N_p>1$),
- (ii) ograniczenia (jawne vs brak),
- (iii) zmienne regulowane (prądy vs prądy+prędkość),
- (iv) struktura (z nadrzędnym PI vs zintegrowana).

Np. „jednokrokowy z ograniczeniami i nadrzędnym PI” jest pełnoprawnym wariantem. Poniżej opisuję je tak, jak funkcjonują w literaturze.

**W1. MPC z pełną optymalizacją i ograniczeniami**
- *Model*: (1.11), często LTV. *Predykcja*: (2.1).
- *Zmienne decyzyjne*: $\mathbf U\in\mathbb R^{2N_c}$ (opcjonalnie także zmienne luzu $\boldsymbol\varepsilon$).
- *Problem*: $\min_{\mathbf U}\ \tfrac12\mathbf U^T\mathbf H\mathbf U+\mathbf f^T\mathbf U$ s.t. $\|\mathbf u_{k+j}\|\le U_{max}$ (stożek 2. rzędu) lub $\mathbf N_h\mathbf u\le U_{dc}/\sqrt3$ (sześciokąt), $\|\mathbf i_{k+i}\|\le I_{max}$ (ograniczenie stanu).
- *Rozwiązanie*: QP/SOCP numerycznie (active set, metody wewnętrzne, gradient projekcyjny, ADMM, np. OSQP – Stellato i in.) albo jawny MPC (Bemporad i in. 2002; w napędach np. Mariethoz i in. 2012).
- *Zalety*: optymalne i bezpieczne przy ograniczeniach (nasycenie napięcia, osłabianie pola). *Ograniczenia*: koszt obliczeniowy, determinizm czasu obliczeń.
- *Koszt obliczeniowy*: $O(n^2)$–$O(n^3)$ na iterację, $n=2N_c$. Na 10–20 kHz realne tylko dla małych $N_c$ i ustalonej liczby iteracji.

**W2. MPC bez jawnych ograniczeń**
- Ten sam model i koszt, brak nierówności. Rozwiązanie zamknięte:
$$
\mathbf U^*=-\mathbf H^{-1}\mathbf f,\quad \mathbf H=\boldsymbol{\mathcal G}^T\bar{\mathbf Q}\boldsymbol{\mathcal G}+\bar{\mathbf R},\quad \mathbf f=\boldsymbol{\mathcal G}^T\bar{\mathbf Q}(\boldsymbol{\mathcal F}\mathbf x_k+\boldsymbol{\mathcal G}_g\mathbf g-\mathbf X^*)-\bar{\mathbf R}\mathbf U_s.\tag{2.3}
$$
- Do sterownika wchodzi tylko pierwszy blok wierszy macierzy $-\mathbf H^{-1}\boldsymbol{\mathcal G}^T\bar{\mathbf Q}$ – **stałe wzmocnienie** (liczone offline, jeśli $\boldsymbol\Phi$ nie zmienia się szybko).
- Ograniczenia: nasycenie napięcia obsługiwane poza optymalizatorem (obcięcie), co niszczy optymalność i powoduje anti-windup-podobne efekty (rozdz. 5).
- Koszt: kilkadziesiąt mnożeń na krok. Zasadniczo struktura „sprzężenie od stanu + feedforward”, spokrewniona z LQR (rozdz. 3).

**W3. Jednokrokowe MPC (one-step)**: $N_p=N_c=1$. Rozwiązanie analityczne (rozdz. 6). Deadbeat to szczególny przypadek $\mathbf R=0$. Najniższy koszt obliczeniowy ($\sim$ 30–100 operacji zmiennoprzecinkowych). Opóźnienie obliczeniowe obsługuje się predykcją o jeden krok.

**W4. MPC z dłuższym horyzontem** ($N_p,N_c>1$). Zmniejsza efekt „zachłanności” (większe $N_p$ pozwala uwzględnić dynamikę nieminimalnofazową efektów, ograniczeń prądu, wpływ opóźnienia, a przy $N_p\to\infty$ odtwarza LQR). W napędach CCS korzyść w czystej regulacji prądu bez ograniczeń jest niewielka (dla jednej osi mamy układ I rzędu z jednym krokiem opóźnienia). Główna wartość dłuższego horyzontu: ograniczenia (zwł. prądowe i napięciowe w osłabianiu pola) oraz podejście zintegrowane (W6). Koszt rośnie jak $O(N^2)$–$O(N^3)$.

**W5. MPC z regulacją prądów.** $\mathbf x=[i_d,i_q]^T$, wartości zadane $\mathbf i^*$ z zewnątrz (PI prędkości, MTPA, osłabianie pola). Koszt (2.2). Wyjście: $\mathbf u_{dq}\to$ SVPWM. Jest to sensowna zastępcza „pętla prądowa” w FOC.

**W6. MPC z regulacją prędkości i prądów (zintegrowane).** $\mathbf x=[i_d,i_q,\omega_m]^T$, model (1.10) zlinearyzowany lub z zamrożonym $\omega_m$. Koszt: $q_\omega(\omega^*-\omega)^2+q_i\|\mathbf i-\mathbf i^*\|^2+\ldots$. Problemy: sztywność, mała wrażliwość $\omega$ na $\mathbf u$, potrzebny dłuższy horyzont (por. Preindl & Bolognani 2013c – wariant FCS) oraz estymacja $T_L$. Szczegóły w rozdz. 4 i 7.

**W7. MPC z nadrzędnym regulatorem prędkości.** Pętla prędkości (PI) generuje $i_q^*$ (a MTPA/FW daje $i_d^*$). Wewnętrzna pętla to W3 lub W5. Jest to rozwiązanie dominujące praktycznie (rozdz. 4, 7).

**Zależności między wariantami.**
- W2 ⊂ W1 (bez nierówności). W3 to W2 lub W1 z $N=1$.
- W5 i W6 różnią się *wektorem stanu i kosztem*. W5 stosuje się z W7 (PI na zewnątrz). W6 zastępuje PI.
- Nadrzędne PI dopuszcza *dowolny* wariant wewnętrzny: W3 ze statyczną saturacją, W1 z ograniczeniami itd.

Porównawcza tabela zbiorcza jest w rozdz. 13.

---

## 3. Teoretyczne podstawy MPC w kontekście napędu PMSM

### 3.1 Zasada działania

W chwili $t_k$ MPC:
1. mierzy/estymuje stan $\mathbf x_k$ (i zakłócenia),
2. z modelu predykcyjnego liczy trajektorię stanów dla ciągu sterowań $\mathbf U$ na horyzoncie predykcji $N_p$,
3. minimalizuje funkcję celu względem $\mathbf U$ przy ograniczeniach,
4. **stosuje tylko pierwszy element** $\mathbf u_k^*$, a w $t_{k+1}$ powtarza całość z nowym pomiarem (**horyzont przesuwający się, receding horizon**).

Powtarzanie z pomiarem zamyka pętlę sprzężenia zwrotnego. Gdyby stosować całą sekwencję bez przeliczania, byłoby sterowanie otwarte.

- **Horyzont predykcji $N_p$** – liczba kroków, na których oceniany jest stan.
- **Horyzont sterowania $N_c\le N_p$** – liczba swobodnych elementów $\mathbf u$ (reszta stała lub $\Delta\mathbf u=0$). Zmniejsza liczbę zmiennych decyzyjnych (Camacho & Bordons 2007; Maciejowski 2002).

### 3.2 Ogólne sformułowanie

$$
\begin{aligned}
\min_{\mathbf u_{k|k},\dots,\mathbf u_{k+N-1|k}}\ & V_f(\mathbf x_{k+N|k})+\sum_{i=0}^{N-1}\ell(\mathbf x_{k+i|k},\mathbf u_{k+i|k})\\
\text{s.t. }&\mathbf x_{k+i+1|k}=\mathbf f_d(\mathbf x_{k+i|k},\mathbf u_{k+i|k}),\ \mathbf x_{k|k}=\mathbf x_k,\\
&\mathbf u_{k+i|k}\in\mathcal U,\quad \mathbf x_{k+i|k}\in\mathcal X,\quad \mathbf x_{k+N|k}\in\mathcal X_f,
\end{aligned}\tag{3.1}
$$
gdzie $\ell$ jest kosztem etapowym, $V_f$ – kosztem terminalnym, $\mathcal U,\mathcal X,\mathcal X_f$ – zbiorami ograniczeń i terminalnym. Dla PMSM: $\mathbf f_d$ z (1.11), $\mathcal U$ – obszar osiągalny napięć (rozdz. 5), $\mathcal X$ – $\|\mathbf i\|\le I_{max}$.

**Stabilność [T].** W wersji bez ograniczeń przy $V_f=\|\mathbf z\|_{\mathbf P}^2$, gdzie $\mathbf P$ jest rozwiązaniem dyskretnego równania Riccatiego (DARE),
$$
\mathbf P=\mathbf Q+\boldsymbol\Phi^T\mathbf P\boldsymbol\Phi-\boldsymbol\Phi^T\mathbf P\boldsymbol\Gamma(\mathbf R+\boldsymbol\Gamma^T\mathbf P\boldsymbol\Gamma)^{-1}\boldsymbol\Gamma^T\mathbf P\boldsymbol\Phi,\tag{3.2}
$$
MPC jest równoważne nieskończonohoryzontowemu LQR, czyli prawu $\mathbf u=-\mathbf K\mathbf z$, $\mathbf K=(\mathbf R+\boldsymbol\Gamma^T\mathbf P\boldsymbol\Gamma)^{-1}\boldsymbol\Gamma^T\mathbf P\boldsymbol\Phi$ (zawsze stabilizującemu przy stabilizowalności/wykrywalności). Przy ograniczeniach gwarancje stabilności wymagają zbioru terminalnego $\mathcal X_f$ i lokalnego prawa kontrolera (Mayne i in. 2000). W praktyce napędowej dobiera się krótkie horyzonty bez formalnego dowodu **[P]**, sprawdzając stabilność symulacyjnie i analitycznie dla modelu domkniętego (np. wzór (6.9)).

**Śledzenie wartości zadanej.** Zmienne $\mathbf z=\mathbf x-\mathbf x^*$, $\mathbf v=\mathbf u-\mathbf u_s$ wprowadzamy tak, by $(\mathbf x^*,\mathbf u_s)$ było stanem ustalonym:
$$
\mathbf x^*=\boldsymbol\Phi\mathbf x^*+\boldsymbol\Gamma\mathbf u_s+\mathbf g\ \Rightarrow\ \mathbf u_s=\boldsymbol\Gamma^{-1}\big[(\mathbf I-\boldsymbol\Phi)\mathbf x^*-\mathbf g\big].\tag{3.3}
$$
Wówczas $\mathbf z_{k+1}=\boldsymbol\Phi\mathbf z_k+\boldsymbol\Gamma\mathbf v_k$. Penalizowanie $\mathbf u$ zamiast $\mathbf v=\mathbf u-\mathbf u_s$ powoduje błąd w stanie ustalonym (wymaga to $\mathbf u\ne0$ do utrzymania $\mathbf x^*\ne0$). To **jest to przesłanka teorii**, a jej pominięcie jest częstym błędem w pracach inżynierskich.

### 3.3 Zasada maksimum Pontriagina (PMP)

**Czy właściwa?** PMP dotyczy problemów sterowania optymalnego w czasie ciągłym. Z perspektywy PMSM jest to właściwe narzędzie analizy struktury sterowania optymalnego (nasycenia), ale nie do obliczeń w czasie rzeczywistym. Wynika to z faktu, że sterownik cyfrowy działa na modelu dyskretnym o krótkim horyzoncie.

**Sformułowanie.** Dla modelu zredukowanego do postaci odchyłkowej $\dot{\mathbf z}=\mathbf A\mathbf z+\mathbf B\mathbf v$ (po odjęciu stanu ustalonego, przy stałym $\omega_e$) i kosztu
$$
J=\tfrac12\mathbf z(t_f)^T\mathbf S\mathbf z(t_f)+\tfrac12\int_{t_0}^{t_f}\big(\mathbf z^T\mathbf Q\mathbf z+\mathbf v^T\mathbf R\mathbf v\big)dt,\quad \mathbf u=\mathbf u_s+\mathbf v\in\mathcal U,
$$
**hamiltonian** to
$$
\mathcal H(\mathbf z,\mathbf v,\boldsymbol\lambda)=\tfrac12\mathbf z^T\mathbf Q\mathbf z+\tfrac12\mathbf v^T\mathbf R\mathbf v+\boldsymbol\lambda^T(\mathbf A\mathbf z+\mathbf B\mathbf v).
$$
**Warunki konieczne:**
- stan: $\dot{\mathbf z}=\partial\mathcal H/\partial\boldsymbol\lambda=\mathbf A\mathbf z+\mathbf B\mathbf v$,
- sprzężony: $\dot{\boldsymbol\lambda}=-\partial\mathcal H/\partial\mathbf z=-\mathbf Q\mathbf z-\mathbf A^T\boldsymbol\lambda$,
- transwersalność: $\boldsymbol\lambda(t_f)=\mathbf S\mathbf z(t_f)$,
- minimalizacja hamiltonianu (wersja dla minimalizacji): $\mathbf v^*(t)=\arg\min_{\mathbf u\in\mathcal U}\mathcal H$.

**Bez ograniczeń**: $\partial\mathcal H/\partial\mathbf v=\mathbf R\mathbf v+\mathbf B^T\boldsymbol\lambda=0\Rightarrow\mathbf v=-\mathbf R^{-1}\mathbf B^T\boldsymbol\lambda$. Przyjęcie $\boldsymbol\lambda=\mathbf P(t)\mathbf z$ daje równanie Riccatiego
$$
-\dot{\mathbf P}=\mathbf A^T\mathbf P+\mathbf P\mathbf A-\mathbf P\mathbf B\mathbf R^{-1}\mathbf B^T\mathbf P+\mathbf Q,\quad\mathbf P(t_f)=\mathbf S,
$$
a prawo sterowania $\mathbf v=-\mathbf R^{-1}\mathbf B^T\mathbf P\mathbf z$ (ciągły LQ). Stąd widać, że MPC bez ograniczeń to w istocie sprzężenie od stanu.

**Z ograniczeniem napięcia (dysk $\|\mathbf u\|\le U_{max}$) i $\mathbf R=r\mathbf I$**: minimalizacja $\tfrac r2\|\mathbf v\|^2+\boldsymbol\lambda^T\mathbf B\mathbf v$ po zbiorze wypukłym daje rzut:
$$
\mathbf u^*=\mathrm{Proj}_{\mathcal U}\big(\mathbf u_s-\tfrac1r\mathbf B^T\boldsymbol\lambda\big).
$$
Dla $r\to0$ hamiltonian jest liniowy względem $\mathbf v$, a minimum leży na brzegu zbioru, a kierunek wyznacza $-\mathbf B^T\boldsymbol\lambda$ (**sterowanie typu bang-bang / nasycone w kierunku**). Interpretacja: przy braku kary na sterowanie i ograniczonym napięciu optymalne napięcie jest maksymalne, co jest podstawą sterowania „minimalnoczasowego” prądem.

**Ograniczenia PMP w tym zastosowaniu [T/P]:**
1. $\mathbf A$ zależy od $\omega_e(t)$ (zakładamy stałość na horyzoncie).
2. Wynik to dwupunktowy problem brzegowy (TPBVP) – nieefektywny w czasie rzeczywistym.
3. Rzeczywisty sterownik jest próbkowany, a sterowanie wykonuje PWM, więc naturalny jest model dyskretny.

**Dyskretny odpowiednik.** Dla (3.1) z modelem liniowym i kwadratowym kosztem lagranżian $\mathcal L=\sum[\ell+\boldsymbol\lambda_{i+1}^T(\boldsymbol\Phi\mathbf z_i+\boldsymbol\Gamma\mathbf v_i-\mathbf z_{i+1})]$ prowadzi do warunków KKT:
$$
\boldsymbol\lambda_i=\mathbf Q\mathbf z_i+\boldsymbol\Phi^T\boldsymbol\lambda_{i+1},\quad \mathbf R\mathbf v_i+\boldsymbol\Gamma^T\boldsymbol\lambda_{i+1}=0\ (+\text{człony ograniczeń}),
$$
czyli dyskretna wersja równań sprzężonych. Przy wypukłości KKT są warunkami koniecznymi **i dostatecznymi**, co jest przewagą nad ogólnym PMP.

### 3.4 Kiedy QP/metody numeryczne zamiast PMP?

- **QP** – model liniowy (LTV), koszt kwadratowy, ograniczenia liniowe lub stożkowe (kółko napięcia aproksymowane wielokątem). Problem jest wypukły, a globalne optimum znajduje się wydajnymi algorytmami.
- **Rozwiązanie zamknięte** – gdy brak ograniczeń lub gdy ograniczenia mają geometrię umożliwiającą rzut (rozdz. 6).
- **Jawny MPC (multi-parametric QP)** – dla małych wymiarów daje kawałkami afiniczne prawo $\mathbf u(\mathbf x)$. Pamięć i czas wyszukiwania rosną szybko z $N$ (Bemporad i in. 2002).
- **NLP / SQP / iteracje w czasie rzeczywistym** – gdy model jest nieliniowy (model (1.10), nasycenie magnetyczne, $\psi(i_d,i_q)$) lub gdy koszt zawiera MTPA online.
- **PMP** – do analizy strukturalnej (bang-bang, singularne łuki, minimalnoczasowe sterowanie), nie do implementacji.

---

## 4. Od ogólnego MPC do sterowania prądami $i_d,i_q$

### 4.1 Krok po kroku

**Krok 1 – wektory stanu i sterowania.** $\mathbf x=[i_d,i_q]^T$, $\mathbf u=[u_d,u_q]^T$. Prędkość $\omega_e$ (z pomiaru/estymaty), $U_{dc}$ i $\theta_e$ to wielkości mierzone/znane, nie decyzyjne. Uzasadnienie: stała czasowa elektryczna $\sim$ ms ≪ mechanicznej, więc prędkość jest „parametrem” na horyzoncie rzędu kilku $T_s$.

**Krok 2 – dyskretyzacja.** (1.11), np. z $\boldsymbol\Phi=e^{\mathbf AT_s}$ (rozdz. 8). Wersja najprostsza (Euler w przód):
$$
\mathbf x_{k+1}=(\mathbf I+T_s\mathbf A)\mathbf x_k+T_s\mathbf B\mathbf u_k+T_s\mathbf d.
$$

**Krok 3 – predykcja.** (2.1). Dla $N_p=1$: $\mathbf x_{k+1}=\boldsymbol\Phi\mathbf x_k+\boldsymbol\Gamma\mathbf u_k+\mathbf g$. Z opóźnieniem jednokrokowym: najpierw $\hat{\mathbf x}_{k+1}=\boldsymbol\Phi\mathbf x_k+\boldsymbol\Gamma\mathbf u_{k-1}+\mathbf g$, a potem optymalizuje się $\mathbf u_k$ względem $\mathbf x_{k+2}$ (rozdz. 8.3).

**Krok 4 – wartości zadane.** $i_q^*$ z regulatora prędkości (PI) lub zadanego momentu $T^*$:
- SPMSM: $i_d^*=0$, $i_q^*=T^*/K_T$;
- IPMSM: $(i_d^*,i_q^*)$ z MTPA (1.6) wraz z (1.5), poniżej prędkości bazowej. Powyżej – osłabianie pola (rozdz. 5.4).
Zawsze po obcięciu do $\sqrt{i_d^{*2}+i_q^{*2}}\le I_{max}$.

**Krok 5 – funkcja kosztu.** (2.2) z $\mathbf Q=\mathrm{diag}(q_d,q_q)$, $\mathbf R=\mathrm{diag}(r_d,r_q)$.

**Krok 6 – optymalne napięcie.** Dla $N=1$ bez ograniczeń (wyprowadzenie w rozdz. 6):
$$
\mathbf u^*=\mathbf u_s+(\boldsymbol\Gamma^T\mathbf Q\boldsymbol\Gamma+\mathbf R)^{-1}\boldsymbol\Gamma^T\mathbf Q\boldsymbol\Phi(\mathbf x^*-\mathbf x_k).
$$
Następnie rzut na zbiór osiągalny $\mathcal U$.

**Krok 7 – napięcia fazowe.** Odwrotna transformacja Parka z kątem **skompensowanym** (rozdz. 8):
$$
u_\alpha=u_d\cos\theta_c-u_q\sin\theta_c,\quad u_\beta=u_d\sin\theta_c+u_q\cos\theta_c,\quad \theta_c=\theta_e+\delta\theta,
$$
a następnie odwrotna transformacja Clarke’a (rozdz. 0) → $u_a,u_b,u_c$.

**Krok 8 – SVPWM.** Odpowiednik algorytmu min-max (wstrzyknięcie składowej zerowej):
$$
u_0=-\tfrac12(\max_x u_x+\min_x u_x),\qquad D_x=\tfrac12+\frac{u_x+u_0}{U_{dc}},\quad x\in\{a,b,c\}.\tag{4.1}
$$
Równoważność z klasycznym SVPWM (czasami wektorów aktywnych i zerowych dzielonymi po równo) wynika z centrowania sygnału wokół połowy zakresu (Holtz 1994). Maksymalna amplituda linearna: gdy jedna z faz ma $u=U\cos 30^\circ$, druga $0$, trzecia $-U\cos30^\circ$ ⇒ $\max-\min=\sqrt3U\le U_{dc}$ ⇒ $U\le U_{dc}/\sqrt3$. Wyprowadzenie dysku w rozdz. 5.

### 4.2 Dlaczego CCS-MPC zwykle tylko do prądów, a prędkość regulowana PI

1. **Rozdział skal czasu [T].** Pętla prądowa ma pasmo $\sim$ 0,5–2 kHz, pętla prędkości $\sim$ 10–100 Hz. Rozdzielenie skal pozwala projektować je niezależnie, a pętla prądowa jest widziana przez prędkość jako szybki napęd momentu.
2. **Liniowość [T].** Model prądowy jest liniowy (przy $\omega_e$ parametrem), co daje tani QP lub rozwiązanie analityczne. Model z prędkością jest dwuliniowy.
3. **Słaba sprzężenie wejścia z prędkością – [Przykład].** Dla $T_s=100\,\mu$s, $p=4$, $\psi_f=0{,}02$ Wb ($K_T=0{,}12$ N·m/A), $J=10^{-4}$ kg·m², $L=1$ mH:
$$
\frac{\partial i_{q,k+1}}{\partial u_{q,k}}\approx\frac{T_s}{L}=0{,}1\ \tfrac AV,\qquad
\frac{\partial \omega_{k+2}}{\partial u_{q,k}}\approx\frac{T_s^2K_T}{JL}=\frac{10^{-8}\cdot0{,}12}{10^{-4}\cdot10^{-3}}=0{,}012\ \tfrac{\text{rad/s}}{\text{V}}.
$$
Prędkość zależy od $u_k$ dopiero w drugim kroku i bardzo słabo. W horyzoncie 1–3 kroków nie da się sensownie „zważyć” błędu prędkości w jednym koszcie z błędami prądu bez ekstremalnego niedopasowania wag (macierz $\mathbf H$ źle uwarunkowana). Aby zobaczyć skutek na prędkość, potrzebny jest horyzont rzędu $J/(K_T\cdot\text{stała})$, czyli setek kroków, albo model z wolnym podsystemem i wielokrotnym próbkowaniem.
4. **Niepewność modelu mechanicznego.** $J,B,T_L$ są znane gorzej niż $R,L$ i zmieniają się (obciążenie). Regulator PI z integratorem zapewnia astatyzm względem $T_L$ bez modelu.
5. **Ograniczenie prądu realizowane prosto**: saturacja wyjścia PI (z anti-windup) = ograniczenie $i_q^*$.
6. **Implementacja**: pętla prędkości może działać z niższą częstotliwością (1–2 kHz), co oszczędza zasoby (multi-rate).

### 4.3 Porównanie podejść A i B

**Podejście A:** PI prędkości → $i_q^*$ → CCS-MPC prądu → $\mathbf u_{dq}$ → SVPWM.
**Podejście B:** zintegrowane CCS-MPC z modelem (1.10): predykcja $\mathbf i,\omega$; koszt $q_\omega(\omega^*-\omega)^2+\|\mathbf i-\mathbf i^*\|^2_{\mathbf Q}+\|\Delta\mathbf u\|^2_{\mathbf R}$; wspólna optymalizacja.

| Kryterium | A | B |
|---|---|---|
| Stabilność | analiza w kaskadzie: wewnętrzna pętla (deadbeat/LQ) + PI; łatwy dowód przy rozdzieleniu skal | wymaga linearyzacji/LTV, brak łatwych gwarancji; ryzyko niedopasowania wag |
| Dynamika | ograniczona pasmem PI, przy dobrze dobranym (np. 50–200 Hz) wystarcza | teoretycznie mniejsze przeregulowania, lepsze wykorzystanie momentu (czas minimalny przy ograniczeniach), ale zyski zależą od dokładności $J,T_L$ |
| Jakość regulacji | astatyzm względem $T_L$ (integrator) | astatyzm wymaga obserwatora $T_L$ lub wprowadzenia akcji całkującej |
| Złożoność obliczeniowa | niska (jedna pętla niska + PI) | wysoka (dłuższy horyzont, QP, stan 3–4D) |
| Łatwość implementacji | wysoka, zgodna z ST MC SDK, łatwe strojenie warstwowe | niska, strojenie wag trudne (skale różne o kilka rzędów) |
| Ograniczenie prądu | przez saturację $i_q^*$ | jawne ograniczenie w QP (zaleta) |
| Odporność na błędy $J,B$ | wysoka (PI) | niska, bo $J,B$ wchodzą do predykcji |

Wniosek: A jest standardem praktycznym. B jest uzasadnione tylko przy specyficznych wymaganiach (czas minimalny, ograniczenia na prędkość i moment, sterowanie położeniem).

---

## 5. Funkcje kosztu i ograniczenia

### 5.1 Przykładowe funkcje kosztu

**(a) Błąd prądów** (kwadratowy):
$$J_i=\sum_{i=1}^{N_p}(\mathbf i^*-\mathbf i_{k+i})^T\mathbf Q(\mathbf i^*-\mathbf i_{k+i}),\ \mathbf Q=\mathrm{diag}(q_d,q_q).$$
Fizycznie – energia błędu prądu. Wagi $q_d\ne q_q$ użyteczne dla IPMSM.

**(b) Prędkość:** $J_\omega=q_\omega\sum_i(\omega^*-\omega_{k+i})^2$. Wagi muszą kompensować różnice skal (przykład w pkt 4.2).

**(c) Regularyzacja sterowania:**
- $\|\mathbf u-\mathbf u_s\|^2_{\mathbf R}$ (preferowana forma, patrz (3.3)),
- $\|\Delta\mathbf u\|_{\mathbf S}^2$, $\Delta\mathbf u_k=\mathbf u_k-\mathbf u_{k-1}$ (daje akcję całkującą w „postaci prędkościowej”, ale nie eliminuje sama błędu stałego bez integracji zakłóceń).

**(d) Ograniczenie zmian napięcia:** $|\Delta u_{d,q}|\le\Delta U_{max}$ **[P]**. Falownik fizycznie może zmieniać napięcie o pełny zakres w jednym $T_s$, więc to decyzja projektowa, mająca ograniczyć szum i pobudzanie rezonansów.

**(e) Funkcja kosztu strumieniowa** (zob. rozdz. 6): $\|\boldsymbol\psi^*-\boldsymbol\psi_{k+1}\|^2$ daje izotropowy Hessian dla IPMSM.

### 5.2 Ograniczenia napięciowe: obszar osiągalny falownika

**Wyprowadzenie.** Falownik dwupoziomowy: stan łączników $S_x\in\{0,1\}$. Napięcie fazowe względem punktu neutralnego silnika (układ symetryczny, bez przewodu):
$$
u_x=U_{dc}\Big(S_x-\tfrac13(S_a+S_b+S_c)\Big).
$$
Wektor przestrzenny: $\mathbf u_s=\tfrac23U_{dc}\,e^{j(k-1)\pi/3}$, $k=1..6$ (aktywne); dwa zerowe w środku. Średnie napięcie osiągalne w jednym okresie PWM (kombinacja wypukła wektorów) to **zbiór wypukły** – sześciokąt foremny o wierzchołkach w $\tfrac23U_{dc}e^{j(k-1)\pi/3}$.

Boki sześciokąta mają normalne $\mathbf n_k=[\cos\phi_k,\sin\phi_k]^T$, $\phi_k=\tfrac\pi6+k\tfrac\pi3$, a odległość boku od środka to apotema:
$$
a=\tfrac23U_{dc}\cos\tfrac\pi6=\frac{U_{dc}}{\sqrt3}.
$$
Zatem
$$
\mathcal U_{hex}=\Big\{\mathbf u_{\alpha\beta}:\ \mathbf n_k^T\mathbf u_{\alpha\beta}\le\tfrac{U_{dc}}{\sqrt3},\ k=0..5\Big\}.\tag{5.1}
$$
**W układzie $dq$** sześciokąt obraca się z kątem $\theta_c$. Warunki: $u_d\cos(\phi_k-\theta_c)+u_q\sin(\phi_k-\theta_c)\le U_{dc}/\sqrt3$ – sześć nierówności liniowych o współczynnikach zależnych od kąta, co jest zmienne w czasie i trzeba je liczyć online (sześć sin/cos).

**Okrąg wpisany:** niezależny od kąta,
$$
\mathcal U_{circ}=\{\mathbf u_{dq}:\ u_d^2+u_q^2\le U_{max}^2\},\qquad U_{max}=\kappa\frac{U_{dc}}{\sqrt3},\ \kappa\in(0.9,1).\tag{5.2}
$$
$\kappa<1$ to margines na straty napięciowe, czas martwy i minimalne czasy przewodzenia (pomiar prądu). Okrąg wykorzystuje $\pi/(2\sqrt3)\approx90{,}7\%$ pola sześciokąta. Pełne wykorzystanie sześciokąta (do $2U_{dc}/3$ w wierzchołku) wymaga ograniczeń wielokątnych lub nadmodulacji. Wiąże się to z niższą wartością „liniowej” harmonicznej podstawowej.

**Konsekwencja dla QP:** (5.2) to ograniczenie stożkowe (SOC), (5.1) to ograniczenia liniowe (QP). Często aproksymuje się okrąg ośmio- lub dwunastokątem wpisanym.

### 5.3 Ograniczenia prądowe

$\|\mathbf i_{k+i}\|\le I_{max}$ jest ograniczeniem na **stan**. Ponieważ $\mathbf i_{k+1}=\boldsymbol\Phi\mathbf i_k+\boldsymbol\Gamma\mathbf u_k+\mathbf g$ jest afiniczne względem $\mathbf u_k$, ograniczenie przekłada się na **elipsę napięciową**:
$$\|\boldsymbol\Phi\mathbf i_k+\boldsymbol\Gamma\mathbf u_k+\mathbf g\|^2\le I_{max}^2.$$
Praktyczne podejścia **[P]**:
- obcięcie wartości zadanej $\mathbf i^*$ w okręgu $I_{max}$ z priorytetem (np. $i_q$ lub $i_d$),
- ograniczenie miękkie ze zmienną luzu $\varepsilon\ge0$: koszt $+\rho\,\varepsilon^2$, nierówność $\|\mathbf i\|\le I_{max}+\varepsilon$ (zapewnia dopuszczalność problemu).

### 5.4 Ograniczenia wynikające z prędkości i falownika

Napięcie rotacji w stanie ustalonym (pomijając $R$): $u_d=-\omega_eL_qi_q$, $u_q=\omega_e(L_di_d+\psi_f)$. Warunek $\|\mathbf u\|\le U_{max}$:
$$
(L_di_d+\psi_f)^2+(L_qi_q)^2\le\Big(\frac{U_{max}}{\omega_e}\Big)^2\quad\text{(elipsa napięciowa)},\tag{5.3}
$$
a prąd: $i_d^2+i_q^2\le I_{max}^2$ (okrąg). Elipsa kurczy się z $1/\omega_e^2$. Gdy $\omega_e>U_{max}/\psi_f$ (bez prądu), istnieje **prędkość bazowa**. Powyżej niej wymagane jest osłabianie pola ($i_d<0$): dla $i_q=0$ warunek $|\psi_f-L_d|i_d||\le U_{max}/\omega_e$.

Dla charakterystycznego prądu $i_{ch}=\psi_f/L_d\le I_{max}$ prędkość teoretycznie nieograniczona (środek elipsy $(-\psi_f/L_d,0)$ leży w okręgu prądowym). Dla $i_{ch}>I_{max}$ istnieje maksymalna prędkość $\omega_{max}=U_{max}/(\psi_f-L_dI_{max})$ (przy $i_q\to0$). Dlatego MPC musi znać $U_{max}$ i $\omega_e$ i dostosować $\mathbf i^*$ (łącznie z morfingiem MTPA→FW; Morimoto i in. 1994; Preindl & Bolognani 2013b).

### 5.5 Porównanie podejść do ograniczeń

| | Pełne uwzględnienie (QP) | Bez jawnych ograniczeń + obcięcie | Jednokrokowe analityczne + rzut |
|---|---|---|---|
| Optymalność przy nasyceniu | tak (w sensie kosztu) | nie (obcięcie ≠ optimum) | optymalne dla izotropowego Hessiana; w ogólnym przypadku wymaga równania sekularnego |
| Koszt obliczeniowy | wysoki | minimalny | niski |
| Dopuszczalność ograniczeń stanu | tak | nie | nie (chyba, że przez wartość zadaną) |
| Zachowanie w FW | spójne | ryzyko niestabilności | zależne od projektu wartości zadanej |
| Implementacja na STM32G4 | tylko małe $N$ | łatwa | łatwa |

### 5.6 Konsekwencje pominięcia ograniczeń

1. **Nasycenie napięcia → utrata decoupling i kierunku wektora.** Obcięcie osobno $u_d$ i $u_q$ (kwadrat) zmienia kierunek wektora napięcia, powodując błąd fazy, a więc niepożądane składowe prądu.
2. **Windup.** Jeśli model predykcyjny lub obserwator zakłócenia używa $\mathbf u_{k-1}$ nieobciętego (zamiast faktycznie zrealizowanego), estymaty „odlatują”. Należy zawsze zapisywać sterowanie po obcięciu i modulatorze.
3. **Niestabilność w osłabianiu pola.** Żądany $i_d$ nieosiągalny przy dostępnym napięciu → błąd rośnie, regulator „walczy”, a prąd rośnie ponad $I_{max}$ (zagrożenie dla falownika i magnesów – demagnetyzacja).
4. **Przeregulowania prądu** podczas dużych skoków wartości zadanej.
5. **Brak ochrony prądowej**, jeśli nie ma ograniczeń stanu.

---

## 6. Jednokrokowy CCS-MPC

### 6.1 Sformułowanie

$N_p=N_c=1$, model (1.11). Wprowadzam „odpowiedź swobodną” (dla $\mathbf u=0$):
$$
\bar{\mathbf x}_{k+1}=\boldsymbol\Phi\mathbf x_k+\mathbf g,\qquad \mathbf x_{k+1}=\bar{\mathbf x}_{k+1}+\boldsymbol\Gamma\mathbf u_k.\tag{6.1}
$$
Koszt:
$$
J(\mathbf u)=(\mathbf x^*-\bar{\mathbf x}_{k+1}-\boldsymbol\Gamma\mathbf u)^T\mathbf Q(\cdot)+(\mathbf u-\mathbf u_{ref})^T\mathbf R(\mathbf u-\mathbf u_{ref}).
$$

### 6.2 Rozwiązanie

Gradient: $\nabla_{\mathbf u}J=-2\boldsymbol\Gamma^T\mathbf Q(\mathbf x^*-\bar{\mathbf x}_{k+1}-\boldsymbol\Gamma\mathbf u)+2\mathbf R(\mathbf u-\mathbf u_{ref})=0$, a Hessian $2(\boldsymbol\Gamma^T\mathbf Q\boldsymbol\Gamma+\mathbf R)\succ0$ (jeśli $\mathbf R\succ0$ lub $\boldsymbol\Gamma$ nieosobliwe), więc
$$
\boxed{\mathbf u^*=(\boldsymbol\Gamma^T\mathbf Q\boldsymbol\Gamma+\mathbf R)^{-1}\big[\boldsymbol\Gamma^T\mathbf Q(\mathbf x^*-\bar{\mathbf x}_{k+1})+\mathbf R\mathbf u_{ref}\big]}\tag{6.2}
$$

**Przypadek $\mathbf R=0$ (deadbeat).** Przy odwracalnym $\boldsymbol\Gamma$ (zawsze: $\boldsymbol\Gamma\approx T_s\mathbf B$):
$$
\mathbf u^*=\boldsymbol\Gamma^{-1}(\mathbf x^*-\boldsymbol\Phi\mathbf x_k-\mathbf g).\tag{6.3}
$$
Prąd osiąga wartość zadaną w jednym kroku (w modelu).

**Jawna postać dla Eulera i IPMSM.** $\boldsymbol\Phi=\mathbf I+T_s\mathbf A$, $\boldsymbol\Gamma=T_s\mathbf B$, $\mathbf g=T_s\mathbf d$. Wstawiając i mnożąc przez $\mathbf L/T_s$:
$$
\begin{aligned}
u_d&=\tfrac{L_d}{T_s}(i_d^*-i_d)+Ri_d-\omega_eL_qi_q,\\
u_q&=\tfrac{L_q}{T_s}(i_q^*-i_q)+Ri_q+\omega_eL_di_d+\omega_e\psi_f.
\end{aligned}\tag{6.4}
$$
Człony po prawej to: człon proporcjonalny o wzmocnieniu $L/T_s$ (wysokie!), spadek $R i$, **odsprzęganie** $\mp\omega_eL_{q,d}i_{q,d}$ i SEM. Sprzężenie między osiami wchodzi *wyłącznie* przez człony odsprzęgające, a prawo sterowania to *predykcyjny feedforward + sprzężenie od błędu*.

### 6.3 Interpretacja przez stan ustalony

Zdefiniujmy $\mathbf u_s$ z (3.3), a wtedy dla $\mathbf u_{ref}=\mathbf u_s$ (kara na $\mathbf u-\mathbf u_s$) zachodzi tożsamość $\mathbf x^*-\bar{\mathbf x}_{k+1}-\boldsymbol\Gamma\mathbf u_s=\boldsymbol\Phi(\mathbf x^*-\mathbf x_k)$, więc
$$
\boxed{\mathbf u^*=\mathbf u_s+\mathbf K\,(\mathbf x^*-\mathbf x_k),\quad \mathbf K=(\boldsymbol\Gamma^T\mathbf Q\boldsymbol\Gamma+\mathbf R)^{-1}\boldsymbol\Gamma^T\mathbf Q\boldsymbol\Phi}\tag{6.5}
$$
Dla Eulera $\mathbf u_s=[Ri_d^*-\omega_eL_qi_q^*,\ Ri_q^*+\omega_eL_di_d^*+\omega_e\psi_f]^T$. Zatem **jednokrokowe MPC bez ograniczeń = voltage feedforward (model stanu ustalonego) + P z macierzą wzmocnień $\mathbf K$**. Gdy $\boldsymbol\Gamma,\mathbf Q,\mathbf R$ są diagonalne ($\gamma_{d,q}=T_s/L_{d,q}$), wzmocnienie dla osi $x$ wynosi $K_x\approx\dfrac{q_x\gamma_x}{q_x\gamma_x^2+r_x}\,\Phi_{xx}$. Wartość $\mu_x=\dfrac{q_x\gamma_x^2}{q_x\gamma_x^2+r_x}\in(0,1]$ to **ułamek deadbeat**. Regularyzacja zmniejsza wzmocnienie względem $L/T_s$, wpływając na odporność (pkt 6.5).

### 6.4 Błąd w stanie ustalonym i integracja zakłóceń

Przy błędnych parametrach (hat = model) i $N=1$, w stanie ustalonym ($\mathbf x_{k+1}=\mathbf x_k=\mathbf x$) dla Eulera i $\mathbf R=0$ z (6.4):
$$
\Delta i_x=i_x^*-i_x=\frac{T_s}{\hat L_x}\,\Delta u_{x},
$$
gdzie $\Delta u_x$ to błąd modelu napięcia (np. $\Delta u_q=(R-\hat R)i_q+\omega_e(\psi_f-\hat\psi_f)+\ldots$).
**[Przykład]:** $T_s/L=0{,}1$ A/V. Błąd $\hat\psi_f$ o $-10\%$ ($\Delta\psi=0{,}002$ Wb) przy $\omega_e=1000$ rad/s daje $\Delta u_q=2$ V, czyli błąd prądu **$0{,}2$ A**.

Skoro $\mathbf K$ nie ma akcji całkującej, błąd stały jest nieunikniony. **Rozwiązanie (offset-free MPC; Pannocchia & Rawlings 2003):** rozszerzenie modelu o estymowane zakłócenie napięciowe $\hat{\mathbf v}$:
$$
\mathbf x_{k+1}=\boldsymbol\Phi\mathbf x_k+\boldsymbol\Gamma(\mathbf u_k+\hat{\mathbf v}_k)+\mathbf g,\qquad
\hat{\mathbf v}_k=\hat{\mathbf v}_{k-1}+l\,\boldsymbol\Gamma^{-1}\big(\mathbf x_k-\boldsymbol\Phi\mathbf x_{k-1}-\boldsymbol\Gamma(\mathbf u_{k-1}+\hat{\mathbf v}_{k-1})-\mathbf g\big),\tag{6.6}
$$
$l\in(0,1]$ – wzmocnienie obserwatora (dla $l=1$ estymata natychmiastowa i bardzo szumna). Prawo sterowania: $\mathbf u_k=\mathbf u^*-\hat{\mathbf v}_k$. Estymator całkuje błąd predykcji, więc spełnia rolę integratora. Jest to równoważne (w sensie funkcjonalnym) akcji całkującej PI w FOC, ale powiązanej z modelem **[T/P]**. Wszystkie $\mathbf u$ w (6.6) to faktycznie zrealizowane (po ograniczeniu) napięcia.

### 6.5 Stabilność deadbeat i regularyzacja – analiza skalarna

Jedna oś (zakładam $a=\hat a\approx1$, rozprzężenie idealne), model $i_{k+1}=a\,i_k+b\,u_{k-1}$ (opóźnienie 1 krok), prawo $u_k=(i^*-\hat a\,\hat i_{k+1})/\hat b$, $\hat i_{k+1}=\hat ai_k+\hat bu_{k-1}$. Dla stanu $(i_k,u_{k-1})$ macierz domkniętego układu
$$
\mathbf M=\begin{bmatrix}a&b\\-\hat a^2/\hat b&-\hat a\end{bmatrix},\quad \mathrm{tr}\,\mathbf M=a-\hat a,\quad\det\mathbf M=-a\hat a+b\hat a^2/\hat b.
$$
Dla $a=\hat a=1$, $b=\kappa\hat b$ ($\kappa=\hat L/L$ dla Eulera): $z^2=1-\kappa$. Stabilność: $0<\kappa<2$, czyli $\hat L<2L$. Dla $\kappa=1$ biegun podwójny w zerze (deadbeat dwukrokowy). Dla $\kappa<1$ bieguny rzeczywiste $\pm\sqrt{1-\kappa}$, dla $\kappa>1$ zespolone $\pm j\sqrt{\kappa-1}$ (oscylacje). Regularyzacja zastępuje $1/\hat b$ przez $\mu/\hat b$ i przesuwa bieguny do wnętrza koła jednostkowego, kosztem szybkości. Margines $\hat L<2L$ jest wąski w obecności dodatkowych opóźnień i nasycenia. Jest to analiza uproszczona (zaniedbuje sprzężenia $dq$ i zmianę $a$), a dokładną analizę trzeba wykonać numerycznie.

### 6.6 Kiedy istnieje rozwiązanie zamknięte i ograniczenia nieliniowe

**Warunki:** model liniowy (lub zamrożony), koszt kwadratowy, $N=1$ (lub $N>1$ bez ograniczeń: też zamknięte, ale macierz $\mathbf H^{-1}$ większa), brak ograniczeń lub ograniczenia wypukłe o geometrii pozwalającej na rzut.

**Ograniczenie dyskowe i problem „sekularny”.** Zadanie $\min\tfrac12\mathbf u^T\mathbf H\mathbf u-\mathbf f^T\mathbf u$ przy $\|\mathbf u\|^2\le U_{max}^2$, $\mathbf H=\boldsymbol\Gamma^T\mathbf Q\boldsymbol\Gamma+\mathbf R=\mathrm{diag}(h_d,h_q)$, $\mathbf f=\boldsymbol\Gamma^T\mathbf Q(\mathbf x^*-\bar{\mathbf x})+\mathbf R\mathbf u_{ref}$. KKT: $(\mathbf H+\nu\mathbf I)\mathbf u=\mathbf f$, $\nu\ge0$, $\nu(\|\mathbf u\|^2-U_{max}^2)=0$. Stąd $u_x=f_x/(h_x+\nu)$, a $\nu$ spełnia
$$
\varphi(\nu)=\frac{f_d^2}{(h_d+\nu)^2}+\frac{f_q^2}{(h_q+\nu)^2}=U_{max}^2.\tag{6.7}
$$
Funkcja $\varphi$ jest monotonicznie malejąca dla $\nu\ge-\min h_x$, więc pierwiastek jest jednoznaczny (kilka iteracji Newtona lub bisekcji, ok. 3–5 iteracji). Jeśli $\|\mathbf H^{-1}\mathbf f\|\le U_{max}$, rozwiązanie jest wewnętrzne.

**Przypadek izotropowy** ($h_d=h_q=h$): $\nu=\|\mathbf f\|/U_{max}-h$, więc rozwiązanie to *skalowanie radialne*
$$\mathbf u^*=\mathbf u_{unc}\,\min\Big(1,\frac{U_{max}}{\|\mathbf u_{unc}\|}\Big),$$
które zachowuje kierunek wektora napięcia. Warunek izotropii dla IPMSM: $q_d\gamma_d^2+r_d=q_q\gamma_q^2+r_q$. Dla $\mathbf R=r\mathbf I$ i $\mathbf Q=q\,\mathrm{diag}(L_d^2,L_q^2)$ (**koszt na błędzie strumienia**, gdyż $\mathbf Q$ ma sens $\|\boldsymbol\psi\|^2$) daje $h=qT_s^2+r$. To uzasadnia wybór kosztu strumieniowego dla IPMSM.

**Ograniczenia wielokątne (sześciokąt).** QP w $\mathbb R^2$ z $\le6$ nierównościami: rozwiązanie zamknięte przez enumerację aktywnych zbiorów (wnętrze, ściany, wierzchołki), a więc kilka porównań, ale kod rozgałęziony. Dla $N>1$ z ograniczeniami zwykle brak postaci zamkniętej. Wchodzi QP lub jawny MPC.

**Ograniczenia nieliniowe.** Elipsa prądowa (ograniczenie stanu) i ograniczenia zależne od kąta generują zbiór dopuszczalny będący przecięciem dysku i elipsy; rzut dopuszcza rozwiązanie numeryczne (kilka iteracji), ale nie ma prostej postaci. Dla $N>1$ dochodzi sprzężenie między krokami.

### 6.7 Różne podejścia do jednokrokowego CCS-MPC

| Podejście | Rozwiązanie | Zalety | Wady |
|---|---|---|---|
| (a) Deadbeat ($\mathbf R=0$) (6.3) | $\boldsymbol\Gamma^{-1}(\cdot)$ | najszybsza odpowiedź, trywialne | wrażliwość na $\hat L$, szum prądu wzmocniony przez $L/T_s$, brak ograniczeń |
| (b) Regularyzacja $\|\mathbf u-\mathbf u_s\|^2_{\mathbf R}$ (6.5) | stałe $\mathbf K$ | tłumienie, odporność, „dostrajane” pasmo | błąd stały bez (6.6) |
| (c) Regularyzacja $\|\Delta\mathbf u\|^2$ | (6.2) z $\mathbf u_{ref}=\mathbf u_{k-1}$ | gładkie $\mathbf u$ | wpływa na dynamikę (filtr), bez integracji zakłóceń błąd stały |
| (d) Z obserwatorem zakłóceń (6.6) | (b)+(6.6) | astatyzm, odporność na $\hat R,\hat\psi_f,$ błędy inwertera | dodatkowe strojenie $l$, interakcja z nasyceniem |
| (e) Z rzutem dysk/sekularnym | (6.7) | spójne ograniczenia, bez windup | niewielki wzrost złożoności |
| (f) Koszt strumieniowy | $\mathbf Q\propto\mathbf L^2$ | izotropowy Hessian, rzut radialny | wagi mają inny sens fizyczny |

Podejście (a) odpowiada „predictive deadbeat current control”, szeroko opisanemu w literaturze (porównanie różnych schematów predykcyjnych: Morel i in. 2009). (b)–(d) to MPC w ścisłym sensie z kosztem (2.2). W ocenie funkcjonalnej (b)+(d)+(e) jest **najsensowniejsze** dla implementacji.

---

## 7. Regulacja prędkości i równanie mechaniczne

### 7.1 Wariant 1: nadrzędny regulator PI

**Struktura.** $e_\omega=\omega_m^*-\omega_m$, $T^*=K_p e_\omega+K_i\!\int e_\omega dt$, $i_q^*=T^*/K_T$ (SPMSM) lub $(i_d^*,i_q^*)=\mathrm{MTPA}(T^*)$ (IPMSM), potem saturacja $|i_q^*|\le I_{q,max}$ i przekazanie do CCS-MPC.

**Strojenie.** Zakładając szybką pętlę prądową ($i_q\approx i_q^*$): $J\dot\omega=K_Ti_q-B\omega-T_L$. Dla $T^*$ jako wyjścia PI: $J s^2+(B+K_p)s+K_i=0$ (przy $T=K_p e+\dots$). Przy $\omega_n$ i $\zeta$:
$$
K_p=2\zeta\omega_nJ-B,\qquad K_i=J\omega_n^2.
$$
Wymóg: $\omega_n\ll$ pasmo pętli prądowej (stosunek $\ge5$–10). Wyprowadzenie: z transformaty Laplace’a, $\omega(s)=\dfrac{K_ps+K_i}{Js^2+(B+K_p)s+K_i}\omega^*(s)+\ldots$ (przy wprowadzeniu zer PI do licznika).

**Anti-windup:** saturacja $i_q^*$ wymaga zatrzymania całkowania (clamping) lub back-calculation: $\dot I=K_ie_\omega+K_t(i_q^*-i_{q,unsat}^*)$.

**Zalety**: prostota, astatyzm względem $T_L$, niski koszt. **Wady**: brak jawnego wykorzystania modelu mechanicznego, interakcja nasycenia z nieliniowymi ograniczeniami.

### 7.2 Wariant 2: bezpośrednia dynamika mechaniczna

**Model.** $\mathbf x=[i_d,i_q,\omega_m]^T$. Dyskretyzacja (Euler dla toru mechanicznego, bo skala czasu wolna):
$$
\omega_{k+1}=\omega_k+\frac{T_s}{J}\Big[\tfrac32p\big(\psi_fi_{q,k}+(L_d-L_q)i_{d,k}i_{q,k}\big)-B\omega_k-T_L\Big].
$$
Człon $i_di_q$ jest nieliniowy – linearyzuje się wokół $(i_{d,0},i_{q,0})$ z poprzedniego kroku lub stosuje się tylko dla SPMSM, gdzie znika. W prądach pozostaje $\omega_k$ w $\boldsymbol\Phi(\omega_k)$ („zamrożone” lub przewidywane iteracyjnie).

**Wpływ $T_L$.** Jest to nieznane zakłócenie. Model rozszerzony $[\omega,T_L]$: $T_{L,k+1}=T_{L,k}$, obserwator Luenberga
$$
\begin{bmatrix}\hat\omega_{k+1}\\\hat T_{L,k+1}\end{bmatrix}=\begin{bmatrix}1-\tfrac{T_sB}{J}&-\tfrac{T_s}{J}\\0&1\end{bmatrix}\begin{bmatrix}\hat\omega_k\\\hat T_{L,k}\end{bmatrix}+\begin{bmatrix}\tfrac{T_s}{J}\hat T_{e,k}\\0\end{bmatrix}+\mathbf L_o(\omega_{meas,k}-\hat\omega_k).
$$
Bez estymaty $T_L$ predykcja prędkości w horyzoncie jest obarczona błędem proporcjonalnym do $T_L$, który nie znika.

**Koszt:** $J=\sum_i\big[q_\omega(\omega^*-\omega_{k+i})^2+\|\mathbf i-\mathbf i^*(\cdot)\|^2_{\mathbf Q}\big]+\|\Delta\mathbf u\|^2_{\mathbf S}$, z ograniczeniami $|\mathbf u|\le U_{max}$, $|\mathbf i|\le I_{max}$ (ograniczenie prądu spełnia rolę ograniczenia momentu).

Wariant z prędkością w horyzoncie (Preindl & Bolognani 2013c, w wersji **FCS**) pokazuje, że wymagany jest dłuższy horyzont lub specjalny dobór wag. W CCS wymaga to $N\gg1$ lub modelu o zredukowanym rzędzie (wielokrokowy bloking sterowań: $\Delta\mathbf u$ stałe w blokach).

### 7.3 Porównanie i ocena dla STM32

| | PI + CCS-MPC prądu | Zintegrowany CCS-MPC |
|---|---|---|
| Złożoność | niska | wysoka |
| Zależność od $J,B,T_L$ | mała (PI) | duża |
| Ograniczenie prądu | saturacja $i_q^*$ | jawne w QP |
| Czas obliczeń na krok | $\sim$ jednostki µs | dziesiątki–setki µs |
| Strojenie | warstwowe, intuicyjne | wagi o różnych skalach, trudne |
| Praktyczność na STM32G4 | **bardzo wysoka** | niska–średnia (eksperymentalnie, niska częstotliwość) |

Dla mikrokontrolera STM32G4 praktyczniejszy jest wariant 1. Wariant 2 ma sens, gdy wymagane są jawne ograniczenia na prędkość/moment/położenie i dysponuje się wiarygodnym modelem mechanicznym oraz obserwatorem.

---

## 8. Dyskretyzacja i implementacja numeryczna

### 8.1 Metody dyskretyzacji

Dla $\dot{\mathbf x}=\mathbf A\mathbf x+\mathbf B\mathbf u+\mathbf d$ (z $\mathbf A,\mathbf d$ stałymi na kroku):

**Euler w przód.** $\dot{\mathbf x}\approx(\mathbf x_{k+1}-\mathbf x_k)/T_s$ ⇒
$$\mathbf x_{k+1}=(\mathbf I+T_s\mathbf A)\mathbf x_k+T_s\mathbf B\mathbf u_k+T_s\mathbf d.$$
Błąd lokalny $O(T_s^2)$. Warunek stabilności *jako symulacji* dla wartości własnych $-a\pm j\omega_e$: $(1-aT_s)^2+\omega_e^2T_s^2<1$ ⇒ $T_s<2a/(a^2+\omega_e^2)$. W predykcji jednokrokowej to nie jest warunek stabilności pętli, ale oznacza **zawyżone** moduły: współczynnik wzmocnienia $\approx1+\tfrac12(\omega_eT_s)^2$ zamiast $e^{-aT_s}\le1$.

**Euler wstecz.** $\mathbf x_{k+1}=\mathbf x_k+T_s(\mathbf A\mathbf x_{k+1}+\mathbf B\mathbf u_k+\mathbf d)$ ⇒
$$\mathbf x_{k+1}=(\mathbf I-T_s\mathbf A)^{-1}\big(\mathbf x_k+T_s\mathbf B\mathbf u_k+T_s\mathbf d\big).$$
Jest A-stabilny, ale tłumi (moduł $<1$ nawet dla $a\to0$), co zaniża amplitudę prądów obracających się z $\omega_e$.

**Metoda trapezów (Tustin, Crank–Nicolson).**
$$
\Big(\mathbf I-\tfrac{T_s}{2}\mathbf A\Big)\mathbf x_{k+1}=\Big(\mathbf I+\tfrac{T_s}{2}\mathbf A\Big)\mathbf x_k+T_s\mathbf B\mathbf u_k+T_s\mathbf d
$$
(przy stałych $\mathbf u,\mathbf d$ na kroku). Błąd lokalny $O(T_s^3)$, A-stabilna, zachowuje moduł dla $a=0$ (aproksymacja Padé (1,1)).

**Dokładna dyskretyzacja (ZOH).** Rozwiązanie $\mathbf x(t)=e^{\mathbf A(t-t_k)}\mathbf x_k+\int_0^{t-t_k}e^{\mathbf A\tau}d\tau\,(\mathbf B\mathbf u_k+\mathbf d)$. Dla $t=t_{k+1}$:
$$
\boldsymbol\Phi=e^{\mathbf AT_s},\quad\boldsymbol\Gamma_d=\int_0^{T_s}e^{\mathbf A\tau}d\tau=\mathbf A^{-1}(\boldsymbol\Phi-\mathbf I),\quad\boldsymbol\Gamma=\boldsymbol\Gamma_d\mathbf B,\quad\mathbf g=\boldsymbol\Gamma_d\mathbf d.\tag{8.1}
$$

**Postać zamknięta dla $2\times2$.** Macierz $\mathbf A$ z (1.9) ma ślad $-(a_d+a_q)$ ($a_{d,q}=R/L_{d,q}$) i wartości własne $\sigma\pm j\beta$, gdzie
$$
\sigma=-\tfrac{a_d+a_q}{2},\quad\beta=\sqrt{\omega_e^2-\big(\tfrac{a_d-a_q}{2}\big)^2}.
$$
(Wyznacznik: $a_da_q+\omega_e^2$, więc $\lambda=\sigma\pm\sqrt{(\tfrac{a_d-a_q}2)^2-\omega_e^2}$.) Z twierdzenia Cayleya–Hamiltona:
$$
\boldsymbol\Phi=e^{\sigma T_s}\Big[\cos(\beta T_s)\,\mathbf I+\frac{\sin(\beta T_s)}{\beta}(\mathbf A-\sigma\mathbf I)\Big]\quad(\omega_e>|a_d-a_q|/2).\tag{8.2}
$$
Dla SPMSM ($a_d=a_q=a$, $\beta=\omega_e$): $\boldsymbol\Phi=e^{-aT_s}\begin{bmatrix}\cos\omega_eT_s&\sin\omega_eT_s\\-\sin\omega_eT_s&\cos\omega_eT_s\end{bmatrix}$ – obrót + tłumienie. Odwrotność: $\mathbf A^{-1}=\frac{1}{a^2+\omega_e^2}\begin{bmatrix}-a&-\omega_e\\\omega_e&-a\end{bmatrix}$ (SPMSM).

**[P] Implementacja:** $\boldsymbol\Phi,\boldsymbol\Gamma$ liczone przy każdym zmienionym $\omega_e$ przez rozwinięcie Taylora:
$\boldsymbol\Phi\approx\mathbf I+\mathbf AT_s+\tfrac12(\mathbf AT_s)^2+\tfrac16(\mathbf AT_s)^3$, $\boldsymbol\Gamma_d\approx T_s(\mathbf I+\tfrac12\mathbf AT_s+\tfrac16(\mathbf AT_s)^2)$. Dla $\omega_eT_s<0{,}3$ rzędu 3 daje błąd względny $<10^{-3}$. Aktualizacja może być wolniejsza niż pętla prądowa (np. co 10 kroków), bo $\omega_e$ zmienia się wolno (wystarczy sprawdzić).

### 8.2 Wpływ okresu próbkowania

- Małe $T_s$: wysokie wzmocnienie deadbeat $L/T_s$ → wzmocnienie szumu pomiarowego (kwantyzacja ADC, zakłócenia) i szumu prądu.
- Duże $T_s$: wzrost błędu predykcji, rosnące $\omega_eT_s$ (np. $f_e=1$ kHz, $T_s=50\,\mu$s: $\omega_eT_s=0{,}314$ rad $\approx18^\circ$ – obrót stanu między próbkami nieuwzględniony przez Eulera, co daje błąd fazy).
- Wymóg: $T_s\ll L/R$ (zwykle tak) i $\omega_eT_s\ll1$ (spełnione do $\omega_e\sim$ kilka tys. rad/s przy 20 kHz).

### 8.3 Opóźnienia – obliczeniowe i PWM

**Oś czasu [P].** Pomiar w $t_k$ (wyzwalany w środku okresu PWM, zob. rozdz. 9), obliczenie w $[t_k,t_{k+1})$, przeładowanie rejestrów porównania w $t_{k+1}$, więc napięcie $\mathbf u_k$ działa w $[t_{k+1},t_{k+2})$. Zatem:
$$
\mathbf x_{k+1}=\boldsymbol\Phi\mathbf x_k+\boldsymbol\Gamma\mathbf u_{k-1}+\mathbf g,\qquad \mathbf x_{k+2}=\boldsymbol\Phi\mathbf x_{k+1}+\boldsymbol\Gamma\mathbf u_k+\mathbf g.\tag{8.3}
$$
Pierwsze równanie to **predykcja kompensująca opóźnienie**: $\hat{\mathbf x}_{k+1}=\boldsymbol\Phi\mathbf x_k+\boldsymbol\Gamma\mathbf u_{k-1}+\mathbf g$ (ze znanym $\mathbf u_{k-1}$). Prawo sterowania z rozdz. 6 stosujemy do $\hat{\mathbf x}_{k+1}$:
$$
\mathbf u_k=\mathbf u_s+\mathbf K(\mathbf x^*_{k+1}-\hat{\mathbf x}_{k+1}).
$$
Gdyby tego nie zrobić, układ ma dodatkowe opóźnienie transportowe $z^{-1}$ w pętli i dla deadbeat znacznie gorszy margines (porównaj pkt 6.5, gdzie delay jest uwzględniony przez kompensację).

**Kąt dla PWM.** Napięcie $\mathbf u_k$ działa w przedziale, którego środek leży przy $\theta_k+\tfrac32\omega_eT_s$. Zalecany kąt w odwrotnej transformacji Parka:
$$
\theta_c=\theta_{e,k}+\tfrac32\omega_eT_s
$$
(1 okres opóźnienia obliczeń/PWM + 1/2 okresu ZOH). Pominięcie powoduje błąd fazy napięcia równy $\tfrac32\omega_eT_s$ ($27^\circ$ przy $\omega_eT_s=0{,}314$), co psuje odsprzęganie. W układzie $dq$ stałe napięcie $\mathbf u_{dq}$ przez okres w rzeczywistości obraca się o $\omega_eT_s$. Efektywne napięcie jest zmniejszone o czynnik $\mathrm{sinc}(\omega_eT_s/2)$ (np. $0{,}996$ przy $\omega_eT_s=0{,}314$), co jest zwykle pomijalne.

**Pomiar prądu.** Dla pomiaru w środku okresu PWM (symetryczna modulacja) próbka odpowiada średniej wartości w okresie (tętnienie przechodzi przez wartość średnią), więc sample = średnia, a model dyskretny zgodny z modelem uśrednionym. Dodatkowa średnia z $\tfrac12T_s$ opóźnienia wynika z pozycji próbki, co uwzględnia indeksowanie (8.3).

### 8.4 Predykcja na kolejną chwilę próbkowania

Gdy $\omega_e$ zmienia się w $t_k\to t_{k+1}$: $\omega_{e,k+1}\approx\omega_{e,k}+T_s\dot\omega_e$; przy małych przyspieszeniach efekt pomijalny. Dla $N>1$ lepiej korzystać z $\boldsymbol\Phi(\omega_{e,k+i})$ lub liniowej ekstrapolacji. Kąt: $\theta_{e,k+1}=\theta_{e,k}+\omega_eT_s$.

### 8.5 Wpływ błędów parametrów na predykcję

- **$\hat L$:** zmienia wzmocnienie pętli: $\kappa=\hat L/L$ (rozdz. 6.5), stabilność dla $0<\kappa<2$ (w przybliżeniu), a $\hat L>L$ → oscylacje, $\hat L<L$ → wolniejsza odpowiedź. Przy nasyceniu $L_q$ spada z prądem (typowo kilkadziesiąt %), więc stały $\hat L_q$ prowadzi do niedoszacowania.
- **$\hat R$:** błąd stały $\Delta i=\tfrac{T_s}{\hat L}\Delta R\,i$. $R$ rośnie z temperaturą (Cu: $\sim0{,}39\%$/K), więc przy 100 K zmiany $R$ nawet $+40\%$.
- **$\hat\psi_f$:** błąd stały w $i_q$ proporcjonalny do $\omega_e\Delta\psi_f$; magnesy NdFeB tracą strumień ok. $0{,}1\%/\text{K}$.
- **Zmiany $\boldsymbol\Phi$ błędne przy $\omega_e$ błędnym:** złe odsprzęganie.
- **Błąd położenia $\Delta\theta$** (np. encoder, offset): rotacja napięcia, więc zamiast $u_d,u_q$ działają $\mathbf R(\Delta\theta)\mathbf u$ – błąd odsprzęgania i bias momentu.
- **Rola obserwatora zakłóceń (6.6):** kompensuje błędy $\hat R,\hat\psi_f$ (stałe) w stanie ustalonym, ale nie naprawia błędu $\hat L$ (zmiana wzmocnienia, nie offsetu).

---

## 9. Praktyczna implementacja CCS-MPC na STM32

### 9.1 Architektura sprzętowa i programowa

**Platforma:** STM32G4 (np. G431/G474): rdzeń Cortex-M4F do 170 MHz z FPU pojedynczej precyzji, akceleratory CORDIC (sin/cos/atan/sqrt w formacie q1.31/q1.15) i FMAC (filtry), ADC 12-bit (do 4 MSps) z DMA, wzmacniacze operacyjne wewnętrzne (pomiar z boczników), TIM1/TIM8 (zaawansowane, 3 kanały komplementarne, czas martwy, PWM symetryczny), wejścia enkodera/Hall (TIM2–5). Szczegóły: reference manual RM0440.

**Przepływ sygnałów:**
```
PWM (TIM1, center-aligned, f_PWM = f_s) ──► TRGO/CCx ──► ADC (injected: i_a, i_b [, i_c], U_dc) ──► ISR
Enkoder/Hall/obserwator ──► θ_m, ω_m (estymacja, filtracja)
                                  │
              ┌───────────────────┴────────────────────┐
  [pętla powolna 1–2 kHz]  PI prędkości → T* → MTPA/FW → i_d*,i_q*  (obcięcie I_max)
                                  │
  [pętla szybka f_s]  Clarke → Park → predykcja x̂_{k+1} → MPC (Φ,Γ,K,u_s) → rzut na U_max
                       → odwrotny Park (θ_c) → min-max (4.1) → CCRx
```

**Estymacja i filtracja zmiennych [P]:**
- **Prądy:** pomiar w środku okresu PWM (wyzwalanie ADC) – brak potrzeby filtra w pętli, ewentualnie nadpróbkowanie 2–4× i uśrednianie. Odjęcie offsetu (kalibracja przy zerowym prądzie), korekta wzmocnienia. Przy bocznikach dolnych – okno pomiaru zależy od czasu przewodzenia dolnych tranzystorów (minimalny czas załączenia, rekonstrukcja z dwóch faz).
- **Napięcie $U_{dc}$:** pomiar i filtr dolnoprzepustowy (np. IIR 1. rzędu) lub wartość chwilowa dla $U_{max}$.
- **Położenie/prędkość:** enkoder inkrementalny (TIM w trybie enkodera) → $\theta_m$; prędkość z różniczkowania z filtracją lub obserwatora typu PLL/Luenberga (rząd 2: $\theta,\omega$). W wariancie bezczujnikowym – obserwator strumienia, SMO, EKF (Bolognani i in. 1999), czego zakres wykracza poza to opracowanie.
- **Zakłócenie:** obserwator (6.6), opcjonalnie obserwator $T_L$.

### 9.2 Kolejność operacji w jednym cyklu (ISR) [P]

1. Zdarzenie ADC (JEOC) w środku okresu PWM – odczyt $i_a,i_b$ (i $i_c=-i_a-i_b$), $U_{dc}$.
2. Skalowanie, odjęcie offsetu, sprawdzenie zabezpieczeń (nadprąd, nadnapięcie).
3. Odczyt licznika enkodera, $\theta_m$, $\theta_e=p\theta_m$ (modulo $2\pi$), prędkość $\omega_e$ (z filtra/obserwatora).
4. Clarke → Park ($\sin\theta_e,\cos\theta_e$ z CORDIC/tablicy) → $\mathbf x_k=[i_d,i_q]^T$.
5. Obserwator zakłócenia (6.6) aktualizowany na podstawie $\mathbf x_k$, $\mathbf x_{k-1}$, **zapisanego** $\mathbf u_{k-1}$ (po rzucie i modulatorze).
6. Predykcja kompensująca opóźnienie: $\hat{\mathbf x}_{k+1}=\boldsymbol\Phi\mathbf x_k+\boldsymbol\Gamma(\mathbf u_{k-1}+\hat{\mathbf v}_{k-1})+\mathbf g$.
7. (Co $N_\omega$ cykli) PI prędkości → $T^*$ → $i_q^*$ (MTPA/FW dla IPMSM) → obcięcie do $I_{max}$.
8. Aktualizacja macierzy $\boldsymbol\Phi,\boldsymbol\Gamma,\mathbf u_s,\mathbf K$ (jeśli $\omega_e$ zmienione ponad próg).
9. Obliczenie $\mathbf u^*=\mathbf u_s+\mathbf K(\mathbf x^*-\hat{\mathbf x}_{k+1})-\hat{\mathbf v}_k$.
10. Rzut na $U_{max}=\kappa U_{dc}/\sqrt3$ (skalowanie radialne lub (6.7)).
11. Odwrotny Park z $\theta_c=\theta_e+\tfrac32\omega_eT_s$ → $u_\alpha,u_\beta$ → odwrotny Clarke → $u_{a,b,c}$.
12. Wzór (4.1) → duty $D_x$ → wartości CCR $=D_x\cdot ARR$ (zapis do rejestrów z preload).
13. Zapis $\mathbf u_k$ (zrealizowanego) do pamięci dla następnego cyklu. Aktualizacja diagnostyki.

### 9.3 Budżet obliczeniowy [szacunek – do pomiaru]

Przy 170 MHz: $f_s=20$ kHz ⇒ $\approx8500$ cykli (50 µs), $f_s=10$ kHz ⇒ $\approx17000$ cykli (100 µs). **Zalecenia:** wszystkie literały `float` z sufiksem `f` (double jest emulowany programowo), `sqrtf` mapuje się na instrukcję FPU, `sinf/cosf` z biblioteki są kosztowne (100+ cykli), więc stosować CORDIC lub tablicę.

| Wariant | Szacunek (cykle) | Komentarz |
|---|---|---|
| FOC z PI (odniesienie) | ~1000–2500 | typowe wartości; zależnie od realizacji |
| Jednokrokowe MPC (W3) z delay comp. i rzutem radialnym | ~1000–2500 (całość ISR) | dodatkowy koszt MPC $\sim$ 50–150 mnożeń |
| $N=2$–$3$, bez ograniczeń, $\mathbf K$ offline (W2/W4) | j.w. + <100 | wzmocnienie stałe |
| $N=2$–$3$, QP, gradient projekcyjny/ADMM, 15–20 iteracji | 4000–10000 | $n=2N=4$–$6$ zmiennych, ~200–500 cykli na iterację – 20 kHz na granicy, 10 kHz realne |
| Zintegrowany (W6), $N\ge5$–$10$ | $\gg10^4$ | niemożliwe przy $f_s$ pętli prądowej, tylko wolniejsza pętla zewnętrzna |
| Jawny MPC (piecewise affine) | zależy od liczby regionów | przeszukiwanie drzewa binarnego, pamięć |

**Najbardziej realistyczne dla STM32G4 przy 10–20 kHz:** W3 (jednokrokowe) + W5/W7 + (6.6) + rzut radialny/sekularny. W granicach możliwości: $N=2$–$3$ z ograniczeniami przy 10 kHz, o ile liczba iteracji jest ustalona (determinizm), z warm-startem z poprzedniego rozwiązania.

**Pozostałe uwagi implementacyjne [P]:**
- Priorytety przerwań: ISR pętli prądowej najwyższy, pętla prędkości w tym samym ISR (licznik) lub w niższym.
- Czas obliczeń musi być deterministyczny (stała liczba iteracji, brak pętli warunkowych o zmiennej długości).
- Zabezpieczenie przed `NaN` i dzieleniem przez zero (np. $\|\mathbf u_{unc}\|$ w rzucie).
- Czas martwy: kompensacja (nieliniowość napięcia falownika, zależna od znaku prądu) – wpływa na efektywne napięcie przy małych prędkościach i jest postrzegana jako zakłócenie $\hat{\mathbf v}$.

---

## 10. Identyfikacja parametrów silnika PMSM

### 10.1 Rezystancja $R$

**Znaczenie:** spadek napięcia $Ri$ w modelu, człon tłumienia w $\mathbf A$, składnik $\mathbf u_s$.

**Pomiar DC.** Wymuszenie prądu stałego przez dwie fazy (trzecia swobodna) lub tak, jak w pkt 10.2: dla pary faz w szeregu $R_{LL}=2R$ (gwiazda). Przy prądzie $I_{dc}$ i napięciu $U_{dc,meas}$ między zaciskami: $R=U/(2I)$. W przypadku identyfikacji przez falownik trzeba uwzględnić nieliniowość falownika (czas martwy, spadki na tranzystorach), więc stosuje się **dwa poziomy prądu**: $R=\dfrac{U_1-U_2}{2(I_1-I_2)}$, co eliminuje stały spadek. Dokładność: metoda czteroprzewodowa (Kelvin) multimetrem lub mostkiem. Temperaturowa zależność: $R(T)=R_{20}[1+\alpha_{Cu}(T-20^\circ\mathrm C)]$, $\alpha_{Cu}\approx0{,}0039$ K$^{-1}$.

**Wpływ niedokładności:** błąd stały $\Delta i=\tfrac{T_s}{\hat L}\Delta R\,i$ (rozdz. 6.4). Zmiana $R$ z temperaturą to główny powód stosowania obserwatora zakłócenia lub estymacji online.

### 10.2 Indukcyjności $L_d,L_q$

**Znaczenie:** współczynniki w $\mathbf A$, $\mathbf B$, $\mathbf u_s$, wzmocnienie pętli ($\kappa=\hat L/L$).

**Metody:**
1. *Pomiar mostkiem LCR (standstill, AC)* przy zablokowanym wirniku. Dla wirnika w osi $d$ i prądzie w fazie $a$ z powrotem przez $b$ i $c$ (połączone), $i_b=i_c=-i_a/2$. Z (1.3) w układzie niezmiennym amplitudowo $\psi_a=\psi_d$ i $\psi_b=\psi_c=-\psi_a/2$, więc napięcie między zaciskiem $a$ a $b\|c$ wynosi $\tfrac32u_a$. Indukcyjność zmierzona $L_{meas}=\tfrac32L_d$, a rezystancja $R_{meas}=\tfrac32R$, co daje
$$L_d=\tfrac23L_{meas}(\theta_e=0),\qquad L_q=\tfrac23L_{meas}(\theta_e=90^\circ).$$
Dla $L_q$ wirnik musi być zablokowany mechanicznie w odpowiedniej pozycji (lub zastosować przebieg bez składowej stałej).
2. *Test odpowiedzi skokowej:* skok napięcia $u_d$ (rotor w osi $d$): $i_d(t)=\tfrac{U}{R}(1-e^{-t/\tau})$, $\tau=L_d/R$ ⇒ $L_d=R\tau$.
3. *Wstrzyknięcie sygnału wysokoczęstotliwościowego* (HF) przez falownik: $L=\dfrac{|\hat U|}{\omega_h|\hat I|}\sin\varphi$, gdy $\omega_hL\gg R$.
4. *Testy dynamiczne* (przy pracy): mapy $\psi_{d,q}(i_d,i_q)$ przez całkowanie napięcia (po odjęciu $Ri$) – dla nasycenia.

**Wymagany sprzęt:** mostek LCR (częstotliwość reprezentatywna, np. 1 kHz), zasilacz DC, oscyloskop z sondą prądową, falownik z możliwością generowania testów, blokada wirnika.

**Wpływ niedokładności:** zmiana wzmocnienia pętli i *margines stabilności* ($\hat L<2L$); błąd odsprzęgania $\omega_e\Delta L\,i$; w MTPA błędy $\Delta L$ dają niewłaściwy $i_d^*$.

### 10.3 Strumień magnesów $\psi_f$

**Znaczenie:** SEM rotacji $\omega_e\psi_f$, stała momentu $K_T=\tfrac32p\psi_f$.

**Wyprowadzenie z SEM.** Przy napędzaniu silnika obcym napędem (rozwarte zaciski) SEM fazy ma amplitudę $e=\omega_e\psi_f$. Napięcie międzyfazowe skuteczne: $E_{LL,rms}=\sqrt3\,e/\sqrt2$. Zatem
$$
\boxed{\psi_f=\frac{\sqrt2\,E_{LL,rms}}{\sqrt3\,\omega_e}=\sqrt{\tfrac23}\,\frac{E_{LL,rms}}{p\,\omega_m}}\tag{10.1}
$$
Pomiar: oscyloskop (amplituda szczytowa napięcia międzyfazowego: $\psi_f=E_{LL,pk}/(\sqrt3\,\omega_e)$), prędkość z tachometru/enkodera.

**Metoda z pracy napędu (zastępczo):** w stanie ustalonym $i_d=0$: $\psi_f=(u_q-Ri_q)/\omega_e$ (z (1.4), $di_q/dt=0$), przy czym należy użyć napięcia zadanego skorygowanego o nieliniowość falownika.
**Metoda momentowa:** $K_T=T_e/i_q$ z czujnika momentu ⇒ $\psi_f=\tfrac23K_T/p$.
**Wpływ niedokładności:** błąd stały (rozdz. 6.4); temperatura magnesów zmienia $\psi_f$, co należy kompensować (online).

### 10.4 Moment bezwładności $J$ i tarcie $B$

**Znaczenie:** dynamika prędkości (7.2), strojenie PI, predykcja w wariancie zintegrowanym.

**Test przyspieszenia (J):** przy stałym prądzie $i_q$ (stały $T_e=K_Ti_q$), w zakresie liniowym: $J=\dfrac{K_Ti_q-B\omega-T_L}{\dot\omega}$. Dla małych prędkości i $B\omega$ pomijalnego: $J=K_Ti_q\,\Delta t/\Delta\omega$.
**Test wybiegu (coast-down):** $J\dot\omega=-B\omega-T_c\,\mathrm{sgn}\,\omega$. Dla samego tarcia lepkiego: $\omega(t)=\omega_0e^{-Bt/J}$ ⇒ $J/B$ z logarytmu, a $B$ z testu stałej prędkości.
**Regresja:** $T_{e,k}=J\dot\omega_k+B\omega_k+T_c\,\mathrm{sgn}\,\omega_k+T_L$ – model liniowy w $\boldsymbol\theta=[J,B,T_c,T_L]^T$. Test w obu kierunkach rozdziela stałe $T_L$ od tarcia Coulomba (odwraca znak $T_c$).
**B:** z $K_Ti_q$ w stanie ustalonym przy kilku prędkościach: $K_Ti_q=B\omega+T_c$ (prosta, nachylenie $B$).

**Sprzęt:** enkoder wysokiej rozdzielczości, ewentualnie czujnik momentu. **Wpływ:** w wariancie z PI – tylko strojenie PI. W wariancie zintegrowanym – błąd predykcji prędkości i momentu.

### 10.5 Liczba par biegunów $p$

Z danych katalogowych lub: ręcznie obracając wał o jeden obrót mechaniczny i licząc okresy SEM (lub przejścia przez zero) – $p=f_e/f_m=\omega_e/\omega_m$. Alternatywnie: wymusić prąd DC wzdłuż osi $\alpha$ i zliczać stabilne położenia wyrównania podczas wolnego obrotu. Błąd $p$ jest krytyczny (złe $\theta_e$ i $\omega_e$ → rozsprzężenie).

### 10.6 Metody estymacji parametrów

**Identyfikowalność [T].** W stanie ustalonym (1.4) daje tylko dwa równania:
$$u_d=Ri_d-\omega_eL_qi_q,\qquad u_q=Ri_q+\omega_eL_di_d+\omega_e\psi_f.$$
Dla czterech niewiadomych $(R,L_d,L_q,\psi_f)$ jest to układ **niedookreślony (rząd 2)**. Wszystkie cztery nie są jednocześnie identyfikowalne bez dodatkowego pobudzenia (np. wstrzyknięcie zmiennego $i_d$ lub HF), co wykazano w literaturze (Boileau i in. 2011; Rafaq & Jung 2020). W praktyce estymuje się podzbiór (np. $R$ i $\psi_f$, resztę zostawiając jako znane lub z offline).

**RLS.** Z Eulera dla osi $q$:
$$i_{q,k+1}=\Big(1-\tfrac{T_sR}{L_q}\Big)i_{q,k}+\tfrac{T_s}{L_q}u_{q,k}-\tfrac{T_sL_d}{L_q}\omega_{e,k}i_{d,k}-\tfrac{T_s\psi_f}{L_q}\omega_{e,k}.$$
Regresja $y_k=i_{q,k+1}=\boldsymbol\varphi_k^T\boldsymbol\theta$, $\boldsymbol\varphi_k=[i_{q,k},\ u_{q,k},\ \omega_{e,k}i_{d,k},\ \omega_{e,k}]^T$, $\boldsymbol\theta=[\theta_1,\dots,\theta_4]^T$. Parametry: $L_q=T_s/\theta_2$, $R=(1-\theta_1)/\theta_2$, $L_d=-\theta_3/\theta_2$, $\psi_f=-\theta_4/\theta_2$.
Algorytm z zapominaniem $\lambda\in(0,1]$:
$$
\mathbf k_k=\frac{\mathbf P_{k-1}\boldsymbol\varphi_k}{\lambda+\boldsymbol\varphi_k^T\mathbf P_{k-1}\boldsymbol\varphi_k},\quad
\hat{\boldsymbol\theta}_k=\hat{\boldsymbol\theta}_{k-1}+\mathbf k_k(y_k-\boldsymbol\varphi_k^T\hat{\boldsymbol\theta}_{k-1}),\quad
\mathbf P_k=\tfrac1\lambda(\mathbf I-\mathbf k_k\boldsymbol\varphi_k^T)\mathbf P_{k-1}.
$$
Uwagi: zła identyfikowalność w stanie ustalonym (kondycjonowanie $\mathbf P$, „blow-up” przy $\lambda<1$ i braku pobudzenia), błąd systematyczny ze względu na szum w regresorach (errors-in-variables), nieliniowość falownika. Warto estymować tylko jeden–dwa parametry (np. $R$ i $\psi_f$) z innymi znanymi. Jest to tania metoda (kilkadziesiąt mnożeń).

**EKF.** Stan rozszerzony $\mathbf x_{ext}=[i_d,i_q,\hat R,\hat\psi_f,\ldots]^T$, parametry jako błądzenie losowe ($\dot\theta=0+\mathbf w$). Predykcja $\hat{\mathbf x}^-=\mathbf f(\hat{\mathbf x},\mathbf u)$, $\mathbf P^-=\mathbf F\mathbf P\mathbf F^T+\mathbf Q_n$, aktualizacja $\mathbf K=\mathbf P^-\mathbf H^T(\mathbf H\mathbf P^-\mathbf H^T+\mathbf R_n)^{-1}$, $\hat{\mathbf x}=\hat{\mathbf x}^-+\mathbf K(\mathbf y-\mathbf H\hat{\mathbf x}^-)$, $\mathbf P=(\mathbf I-\mathbf K\mathbf H)\mathbf P^-$, gdzie $\mathbf F=\partial\mathbf f/\partial\mathbf x$ (jakobian). Zalety: uwzględnia szum, może łączyć estymację stanu (prędkość/położenie) i parametrów (Bolognani i in. 1999 – estymacja prędkości i położenia). Wady: strojenie $\mathbf Q_n,\mathbf R_n$ (kluczowe i trudne), koszt $O(n^3)$ (kilka–kilkanaście µs na G4 dla $n\le5$, więc często uruchamiany wolniej), ryzyko rozbieżności przy złej identyfikowalności.

### 10.7 Offline vs online

| | Offline (komisjonowanie) | Online (RLS/EKF/obserwator) |
|---|---|---|
| Parametry | $R,L_d,L_q,\psi_f,J,B,p$ | $R(T),\psi_f(T),L(i)$ |
| Dokładność | wysoka (kontrolowane warunki) | zależna od pobudzenia i szumu |
| Koszt obliczeń | brak (test jednorazowy) | wysoki (EKF) lub niski (RLS) |
| Ryzyko | niskie | rozbieżność, interakcja z regulatorem |
| Śledzenie zmian | brak (temperatura, nasycenie) | tak |

**Rekomendacja [P]:** parametry nominalne offline (R przy kilku temperaturach, $L_d,L_q$ jako mapy, $\psi_f$ z SEM), a online – prosty obserwator zakłócenia (6.6) kompensujący zmiany $R,\psi_f$, ewentualnie RLS dla $R$/$\psi_f$ w stanie ustalonym z weryfikacją pobudzenia.

---

## 11. CCS-MPC i klasyczny FOC

| Aspekt | FOC z PI w $dq$ | CCS-MPC (W3/W5) |
|---|---|---|
| Zasada | PI na błędach $i_d,i_q$ + odsprzęganie | optymalizacja kosztu z predykcji; (6.5): feedforward + $\mathbf K$ |
| Dynamika | pasmo ustawiane $K_p,K_i$, typowo 5–10% $f_s$ | do deadbeat (pasmo ~$f_s/10$) |
| Sprzężenia osi | odsprzęganie jawne (feedforward) | wbudowane w predykcję ($\mathbf u_s,\boldsymbol\Phi$) |
| Ograniczenia | anti-windup (clamping/back-calc.) | naturalnie w problemie (rzut, QP) |
| Odporność na parametry | dobra (integrator) | dobra z obserwatorem (6.6), bez niego błąd stały |
| Złożoność obliczeń | bardzo niska | niska (N=1), wyższa przy QP |
| Strojenie | $K_p=\alpha L$, $K_i=\alpha R$ (IMC) | wagi $\mathbf Q,\mathbf R$ i $l$ |
| Wymagania sprzętowe | minimalne | podobne (N=1), FPU pomocne |
| STM32 | standardowe (np. ST MC SDK) | bezproblemowe dla N=1, ograniczone dla N≥3+QP |

**Zależność strukturalna.** Strojenie PI metodą IMC (Harnefors & Nee 1998): $K_p=\alpha_c L$, $K_i=\alpha_c R$ ($\alpha_c$ – pasmo pętli prądowej) daje sterowanie, które po odsprzęgnięciu i skompensowaniu SEM jest dla stałych parametrów zbliżone strukturalnie do regulatora (6.5) z dodatkowym integratorem. **Wniosek:** dla samej regulacji prądu liniowego bez ograniczeń CCS-MPC N=1 nie wprowadza zasadniczo nowej jakości względem dobrze nastrojonego FOC z odsprzęganiem i kompensacją opóźnienia, to jest wynik analizy struktur, nie obserwacji eksperymentalnej. Różnica pojawia się przy innych aspektach.

**Gdy CCS-MPC daje przewagę:**
- jawne ograniczenia (napięcie, prąd) i praca przy nasyceniu (FW, maksymalne przyspieszenie),
- dłuższy horyzont z wymaganiami wielozmiennymi (zintegrowane sterowanie),
- IPMSM z silnymi sprzężeniami i nieliniowościami (jawne uwzględnienie $L_d\ne L_q$ w predykcji),
- systemy wymagające szybkich odpowiedzi (deadbeat),
- naturalne rozszerzenia (np. ograniczenie $\Delta\mathbf u$, kryteria wielokryterialne),
- redukcja wysiłku strojenia przy wielu osiach/sprzężeniach (choć strojenie wag zastępuje strojenie PI).

**Gdy nie ma istotnych korzyści:**
- SPMSM, praca w zakresie liniowym, bez nasycenia i FW,
- niskie wymagania dynamiczne,
- niedokładny model i brak identyfikacji (MPC jest wrażliwe na model),
- ograniczone zasoby i konieczność prostoty,
- wymagana zgodność z gotowymi stosami (MC SDK).

---

## 12. Literatura

**Uwaga:** DOI uzupełniono z pamięci; oznaczenie *(zweryfikować)* = szczególnie niepewne dane. Zweryfikuj wszystkie w Crossref/IEEE Xplore.

### Książki
1. Camacho E.F., Bordons C., *Model Predictive Control*, 2nd ed., Springer, London, 2007. ISBN 978-1-85233-694-3. (DOI wydania przedruku: 10.1007/978-0-85729-398-5 – *zweryfikować*).
2. Maciejowski J.M., *Predictive Control with Constraints*, Prentice Hall, 2002.
3. Rawlings J.B., Mayne D.Q., Diehl M., *Model Predictive Control: Theory, Computation, and Design*, 2nd ed., Nob Hill Publishing, 2017.
4. Wang L., *Model Predictive Control System Design and Implementation Using MATLAB*, Springer, 2009. DOI: 10.1007/978-1-84882-331-0.
5. Rodríguez J., Cortés P., *Predictive Control of Power Converters and Electrical Drives*, Wiley/IEEE Press, 2012. DOI: 10.1002/9781119941446.
6. Geyer T., *Model Predictive Control of High Power Converters and Industrial Drives*, Wiley, 2016.
7. Krause P.C., Wasynczuk O., Sudhoff S.D., Pekarek S.D., *Analysis of Electric Machinery and Drive Systems*, 3rd ed., Wiley/IEEE Press, 2013. DOI: 10.1002/9781118524336.
8. Kirk D.E., *Optimal Control Theory: An Introduction*, Dover, 2004 (wyd. oryginalne 1970).
9. Pontryagin L.S., Boltyanskii V.G., Gamkrelidze R.V., Mishchenko E.F., *The Mathematical Theory of Optimal Processes*, Wiley, 1962.
10. Boyd S., Vandenberghe L., *Convex Optimization*, Cambridge University Press, 2004.
11. Ljung L., *System Identification: Theory for the User*, 2nd ed., Prentice Hall, 1999.
12. Åström K.J., Wittenmark B., *Computer-Controlled Systems*, 3rd ed., Prentice Hall, 1997.
13. Linder A., Kanchan R., Kennel R., Stolze P., *Model-Based Predictive Control of Electric Drives*, Cuvillier Verlag, Göttingen, 2010.

### Artykuły
14. Bolognani S., Bolognani S., Peretti L., Zigliotto M., „Design and implementation of model predictive control for electrical motor drives”, *IEEE Trans. Ind. Electron.*, vol. 56, no. 6, pp. 1925–1936, 2009. DOI: 10.1109/TIE.2008.2007547.
15. Preindl M., Bolognani S., „Model predictive direct torque control with finite control set for PMSM drive systems, Part 1: Maximum torque per ampere operation”, *IEEE Trans. Ind. Informat.*, vol. 9, no. 4, pp. 1912–1921, 2013. DOI: 10.1109/TII.2012.2227265 *(zweryfikować)*.
16. Preindl M., Bolognani S., „Model predictive direct torque control with finite control set for PMSM drive systems, Part 2: Field weakening operation”, *IEEE Trans. Ind. Informat.*, vol. 9, no. 2, pp. 648–657, 2013. DOI: 10.1109/TII.2012.2220354 *(zweryfikować)*.
17. Preindl M., Bolognani S., „Model predictive direct speed control with finite control set of PMSM drive systems”, *IEEE Trans. Power Electron.*, vol. 28, no. 2, pp. 1007–1015, 2013. DOI: 10.1109/TPEL.2012.2204277 *(zweryfikować)*.
18. Morel F., Lin-Shi X., Retif J.-M., Allard B., Buttay C., „A comparative study of predictive current control schemes for a permanent-magnet synchronous machine drive”, *IEEE Trans. Ind. Electron.*, vol. 56, no. 7, pp. 2715–2728, 2009. DOI: 10.1109/TIE.2009.2018429 *(zweryfikować)*.
19. Kouro S., Cortés P., Vargas R., Ammann U., Rodríguez J., „Model predictive control – A simple and powerful method to control power converters”, *IEEE Trans. Ind. Electron.*, vol. 56, no. 6, pp. 1826–1838, 2009. DOI: 10.1109/TIE.2008.2008349.
20. Vazquez S., Rodriguez J., Rivera M., Franquelo L.G., Norambuena M., „Model predictive control for power converters and drives: Advances and trends”, *IEEE Trans. Ind. Electron.*, vol. 64, no. 2, pp. 935–947, 2017. DOI: 10.1109/TIE.2016.2625238 *(zweryfikować)*. (Uwaga: wcześniejszy przegląd – Vazquez i in., *IEEE Ind. Electron. Mag.*, vol. 8, no. 1, 2014, „Model predictive control: A review of its applications in power electronics”, DOI: 10.1109/MIE.2013.2290138.)
21. Karamanakos P., Liegmann E., Geyer T., Kennel R., „Model predictive control of power electronic systems: Methods, results, and challenges”, *IEEE Open J. Ind. Appl.*, vol. 1, pp. 95–114, 2020. DOI: 10.1109/OJIA.2020.3020184.
22. Karamanakos P., Geyer T., „Guidelines for the design of finite control set model predictive controllers”, *IEEE Trans. Power Electron.*, vol. 35, no. 7, pp. 7434–7450, 2020. DOI: 10.1109/TPEL.2019.2954357.
23. Mayne D.Q., Rawlings J.B., Rao C.V., Scokaert P.O.M., „Constrained model predictive control: Stability and optimality”, *Automatica*, vol. 36, no. 6, pp. 789–814, 2000. DOI: 10.1016/S0005-1098(99)00214-9.
24. Bemporad A., Morari M., Dua V., Pistikopoulos E.N., „The explicit linear quadratic regulator for constrained systems”, *Automatica*, vol. 38, no. 1, pp. 3–20, 2002. DOI: 10.1016/S0005-1098(01)00174-1.
25. Pannocchia G., Rawlings J.B., „Disturbance models for offset-free model-predictive control”, *AIChE J.*, vol. 49, no. 2, pp. 426–437, 2003. DOI: 10.1002/aic.690490213.
26. Stellato B., Banjac G., Goulart P., Bemporad A., Boyd S., „OSQP: An operator splitting solver for quadratic programs”, *Math. Program. Comput.*, vol. 12, pp. 637–672, 2020. DOI: 10.1007/s12532-020-00179-2.
27. Mariethoz S., Domahidi A., Morari M., „High-bandwidth explicit model predictive control of electrical drives”, *IEEE Trans. Ind. Appl.*, vol. 48, no. 6, pp. 1980–1992, 2012. DOI: *do weryfikacji*.
28. Pillay P., Krishnan R., „Modeling, simulation, and analysis of permanent-magnet motor drives, Part I: The permanent-magnet synchronous motor drive”, *IEEE Trans. Ind. Appl.*, vol. 25, no. 2, pp. 265–273, 1989. DOI: 10.1109/28.25541.
29. Morimoto S., Sanada M., Takeda Y., „Wide-speed operation of interior permanent magnet synchronous motors with high-performance current regulator”, *IEEE Trans. Ind. Appl.*, vol. 30, no. 4, pp. 920–926, 1994. DOI: 10.1109/28.297908.
30. Holtz J., „Pulsewidth modulation for electronic power conversion”, *Proc. IEEE*, vol. 82, no. 8, pp. 1194–1214, 1994. DOI: 10.1109/5.301684.
31. Harnefors L., Nee H.-P., „Model-based current control of AC machines using the internal model control method”, *IEEE Trans. Ind. Appl.*, vol. 34, no. 1, pp. 133–141, 1998. DOI: 10.1109/28.658735.
32. Bolognani S., Oboe R., Zigliotto M., „Sensorless full-digital PMSM drive with EKF estimation of speed and rotor position”, *IEEE Trans. Ind. Electron.*, vol. 46, no. 1, pp. 184–191, 1999. DOI: 10.1109/41.744413.
33. Boileau T., Leboeuf N., Nahid-Mobarakeh B., Meibody-Tabar F., „Online identification of PMSM parameters: Parameter identifiability and estimator comparative study”, *IEEE Trans. Ind. Appl.*, vol. 47, no. 4, pp. 1944–1957, 2011. DOI: 10.1109/TIA.2011.2155010.
34. Underwood S.J., Husain I., „Online parameter estimation and adaptive control of permanent-magnet synchronous machines”, *IEEE Trans. Ind. Electron.*, vol. 57, no. 7, pp. 2435–2443, 2010. DOI: 10.1109/TIE.2009.2036029.
35. Rafaq M.S., Jung J.-W., „A comprehensive review of state-of-the-art parameter estimation techniques for permanent magnet synchronous motors in wide speed range”, *IEEE Trans. Ind. Informat.*, vol. 16, no. 7, pp. 4747–4758, 2020. DOI: 10.1109/TII.2019.2944413.
36. Abu-Ali M., Berkel F., Manderla M., Reimann S., Kennel R., Abdelrahem M., „Deep learning-based long-horizon MPC: Robust, high performing, and computationally efficient control for PMSM drives”, *IEEE Trans. Power Electron.*, 2022. *Szczegóły (tom, strony, DOI) do weryfikacji. Nie jestem pewien, czy dotyczy CCS czy FCS (według mojej wiedzy – wariant z długim horyzontem i aproksymacją siecią neuronową), proszę sprawdzić abstrakt przed cytowaniem w kontekście CCS-MPC. Nie mogę potwierdzić innych publikacji Abu-Ali dotyczących wprost CCS-MPC.*

### Dokumentacja producenta
37. STMicroelectronics, *RM0440 – STM32G4 Series advanced Arm®-based 32-bit MCUs, Reference manual*; dokumentacja X-CUBE-MCSDK (Motor Control SDK) – dostępne na stronie st.com.

---

## 13. Podsumowanie

### 13.1 Zestawienie wariantów CCS-MPC

| Wariant | Stan | Horyzont | Ograniczenia | Rozwiązanie | Koszt obliczeń | Uwagi |
|---|---|---|---|---|---|---|
| W1 | $i_{dq}$ | $N_p,N_c\ge1$ | jawne (napięcie, prąd) | QP/SOCP, explicit | wysoki | optymalne przy nasyceniu |
| W2 | $i_{dq}$ | $N\ge1$ | brak (obcięcie) | $\mathbf U^*=-\mathbf H^{-1}\mathbf f$, stałe $\mathbf K$ | niski | zbliżone do LQR |
| W3 | $i_{dq}$ | 1 | brak lub rzut | (6.2), (6.5) | bardzo niski | deadbeat (R=0), z regularyzacją |
| W4 | $i_{dq}$ | $N>1$ | zależnie | W1/W2 | średni–wysoki | przy ograniczeniach i FW |
| W5 | $i_{dq}$ | dowolny | dowolne | j.w. | j.w. | wymaga $\mathbf i^*$ |
| W6 | $i_{dq},\omega$ | długi | jawne | QP/NLP | bardzo wysoki | zintegrowane |
| W7 | $i_{dq}$ + PI | N=1 lub N | dowolne | j.w. + PI | niski | **praktyczny standard** |

### 13.2 Wymagania sprzętowe i obliczeniowe

| Element | Wymaganie |
|---|---|
| MCU | Cortex-M4F/FPU, ≥100 MHz (G4: 170 MHz) |
| PWM | symetryczny, 10–20 kHz, czas martwy |
| ADC | 12 bit, wyzwalanie sprzętowe w środku okresu PWM |
| Czujniki | 2–3 prądy, $U_{dc}$, położenie (enkoder/Hall) |
| Pamięć | kilka kB (parametry, macierze), mała |
| Czas ISR | W3: <30–40% okresu przy 20 kHz; W1 z $N=2$–$3$: tylko 10 kHz |
| Arytmetyka | float32 z FPU |

### 13.3 Rekomendacja dla STM32G4

**Wariant rekomendowany:** **W7 + W3** jako baza.
- Pętla prądowa 10–20 kHz: jednokrokowe CCS-MPC z predykcją kompensującą opóźnienie (8.3), regularyzacją $\|\mathbf u-\mathbf u_s\|^2$, obserwatorem zakłócenia (6.6) i rzutem radialnym/sekularnym na $U_{max}=\kappa U_{dc}/\sqrt3$.
- Wartości zadane: PI prędkości przy 1–2 kHz z anti-windup, MTPA/FW dla IPMSM, obcięcie $I_{max}$.
- Kąt $\theta_c=\theta_e+\tfrac32\omega_eT_s$.
- Estymacja: parametry offline + obserwator.

**Rozszerzenie opcjonalne:** $N=2$–$3$ z ograniczeniami (gradient projekcyjny/ADMM ze stałą liczbą iteracji) przy 10 kHz. Wariant zintegrowany B tylko jako eksperyment.

### 13.4 Lista pozycji do dalszego studiowania (w kolejności)

1. Camacho & Bordons – rozdziały o GPC/DMC i ograniczeniach.
2. Rawlings, Mayne, Diehl – rozdz. 1–2 (LQR, MPC), 5 (stabilność), 1.5 (offset-free).
3. Bolognani i in. 2009; Morel i in. 2009.
4. Preindl & Bolognani 2013 (a–c), Karamanakos & Geyer 2020 (FCS, ale rozdział o modelowaniu i kosztach).
5. Harnefors & Nee 1998 (odniesienie dla porównania z FOC).
6. Pannocchia & Rawlings 2003.
7. Boileau i in. 2011; Rafaq & Jung 2020; Underwood & Husain 2010.
8. Bemporad i in. 2002; Stellato i in. 2020.
9. RM0440 i dokumentacja MC SDK.

### 13.5 Zagadnienia do pogłębienia przed implementacją

1. **Dokładne przesunięcie czasowe pomiar–aktualizacja PWM** w konkretnym układzie (timery/ADC/DMA), bo od tego zależy wzór (8.3) i $\theta_c$.
2. **Kompensacja nieliniowości falownika** (czas martwy, spadki napięcia) i jej współpraca z obserwatorem (6.6).
3. **Modelowanie nasycenia** ($\psi_{d,q}(i_d,i_q)$, mapy) i wpływ na stabilność (przy $\hat L$).
4. **Analiza stabilności** pętli z delay, regularyzacją, obserwatorem i nasyceniem (symulacje w MATLAB/Simulink, analiza biegunów).
5. **Strategia osłabiania pola** i spójna integracja z rzutem napięcia (zakres FW, przełączenia MTPA↔FW).
6. **Działanie przy nadmodulacji** (poza okręgiem $U_{dc}/\sqrt3$, do sześciokąta).
7. **Identyfikowalność online** i warunki pobudzenia dla RLS/EKF.
8. **Algorytmy QP o ustalonej liczbie iteracji** (certyfikacja czasu) dla $N=2$–$3$, warm-start.
9. **Pomiar prądu** (okno pomiarowe przy bocznikach dolnych), kwantyzacja i szum a wzmocnienie $L/T_s$.
10. **Bezczujnikowe wyznaczanie położenia** (jeśli planowane) i jego wpływ na odsprzęganie.
11. **Weryfikacja liczbowa przykładów** z tego opracowania na własnym silniku. Liczby ilustracyjne (rozdz. 4.2, 6.4) to nie dane pomiarowe.