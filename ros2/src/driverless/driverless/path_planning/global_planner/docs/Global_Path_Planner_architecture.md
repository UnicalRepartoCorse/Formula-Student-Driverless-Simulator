# Global Path Planner FSAE Driverless – Funzione obiettivo e vincoli

Dec 8, 2026 · @Mattia Corigliano

Il global planner calcola, sulla mappa dei coni congelata alla fine del giro 1, la linea di gara del punto medio dell'asse posteriore. La trova minimizzando J = J\_κ + ε·J\_s (curvatura + distanza, come in Zhang et al.) con un QP ripetuto più volte (come in Heilmeier et al.), con due vincoli: restare in pista tenendo conto dell'ingombro reale della vettura, e non superare la curvatura permessa dallo sterzo a 24°. Si parte da ε = 0, cioè dalla linea a curvatura minima; il valore di ε adatto alla vettura si sceglie poi con le simulazioni.

## Panoramica

&#91;embedded content: pipeline del global planner · 2 cicli annidati\]

Il ciclo interno ripete il QP con lo stesso ε finché la linea converge. Il ciclo esterno prova i valori di ε; la scelta finale avviene in FSDS con il vostro controllore.

## Ingressi, convenzioni e parametri

Il planner lavora su un solo punto della vettura, il centro dell'asse posteriore P, e su una sola mappa: quella dei coni, congelata alla chiusura del giro 1.

- **Ingressi:** posizioni dei coni del bordo sinistro e del bordo destro nel frame della mappa SLAM; centerline del centerline\_node; parametri della tabella.
- **Convenzioni:** pista chiusa, percorsa in un solo verso; n\_i è la normale unitaria a sinistra del verso di marcia; α\_i > 0 sposta la linea verso sinistra; curvatura positiva nelle curve a sinistra; lunghezze in metri, angoli in radianti.
- **Indici:** i = 1, …, N sui nodi, in modo ciclico: il nodo N+1 è il nodo 1.

| Parametro | Simbolo | Valore iniziale | Note |
| --- | --- | --- | --- |
| Passo | L | 1,58 m | report del local planner |
| Sterzo massimo | δ\_max | 24° | da verificare come angolo reale alla ruota |
| Curvatura massima | κ\_bound | 0,282 rad/m | tan δ\_max / L |
| Larghezza vettura | b | da misurare |  |
| Distanza asse posteriore → muso | a\_f | da misurare |  |
| Distanza asse posteriore → coda | a\_r | da misurare |  |
| Distanza asse posteriore → baricentro | l\_r | 0,745 m | report del local planner; serve solo a convertire l'uscita |
| Passo di discretizzazione | Δs | 0,5 m | proposta, da validare |
| Margine di sicurezza per nodo | w\_s,i | costante all'inizio | cono + mappa + inseguimento |
| Peso della distanza | ε | 0 | poi griglia, vedi Ricerca di ε |
| Smorzamento delle iterazioni | c\_1, c\_2 | 1/3, 2/3 | Heilmeier |
| Soglia di arresto | Δκ\_max | 0,005 rad/m | Heilmeier |
| Iterazioni massime | K\_max | 10 | proposta |
| Limiti g-g prudenti | a\_x,max, a\_y,max | circa 0,4 g | valore del local planner, da confermare |
| Velocità massima | v\_max | da fissare |  |

Il regolamento fissa il campo di lavoro: pista larga almeno 3 m, diametro di sterzata minimo 9 m, giro di circa 200–500 m, prova di dieci giri ([FS Rules 2026](https://www.formulastudent.de/fileadmin/user_upload/all/2026/rules/FS-Rules_2026_v1.0.pdf), D8.1 e D8.3), coni distanti al massimo 5 m nel verso di marcia ([FS Driverless Specification 2026](https://www.formulastudent.de/fileadmin/user_upload/all/2026/rules/FS_Driverless_Specification_2026_v1.1.pdf), DS 1.1).

## Pre-trattamento della pista

Prima del QP la mappa dei coni diventa una linea di riferimento chiusa e liscia, con normali, larghezze e angoli dei bordi in ogni nodo. I passi seguono Heilmeier (sez. 3.4.2), adattati ai coni.

1. **Bordi.** I coni di ciascun lato si ordinano nel verso di marcia e si interpolano con una spline cubica chiusa: bordo sinistro B\_L, bordo destro B\_R.
2. **Riferimento iniziale.** Si parte dalla centerline del centerline\_node: interpolazione lineare a passo fine, poi spline di approssimazione per togliere il rumore dei coni.
3. **Ricampionamento.** Una spline chiusa d'interpolazione fornisce i punti p\_i = (x\_i, y\_i), i = 1, …, N, a passo costante Δs.
4. **Normali e larghezze.** n\_i è la normale unitaria a sinistra in p\_i. w\_L,i e w\_R,i sono le distanze lungo n\_i da p\_i ai punti in cui la normale incontra B\_L e B\_R.
5. **Direzioni.** ψ\_i è la direzione della linea di riferimento in p\_i; θ\_L,i e θ\_R,i sono le direzioni delle tangenti a B\_L e B\_R in quei punti d'incontro.
6. **Controllo delle normali.** Le normali vicine non devono incrociarsi dentro la pista: in ogni nodo il raggio di curvatura 1/|κ\_ref,i| deve superare la larghezza sul lato interno. Se non succede si aumenta la lisciatura (Heilmeier, sez. 4.3); se non basta si passa alla griglia di Zhang (sezione successiva).

&#91;embedded content: normale, larghezze e direzioni in un nodo · passi 4 e 5\]

La normale n\_i parte da p\_i e incontra i bordi nei due cerchi: w\_L,i e w\_R,i sono le lunghezze dei due tratti. Lì le frecce sono le tangenti ai bordi, θ\_L,i e θ\_R,i; l'angolo che formano con ψ\_i è il γ del vincolo di ingombro. Sulla stessa normale il QP sceglie α\_i, cioè il punto r\_i: a convergenza i punti r\_i formano la raceline in uscita.

I passi 3–5 si ripetono a ogni iterazione, perché dalla seconda in poi il riferimento è la linea appena calcolata.

## Variabili di decisione e geometria

Le incognite sono N numeri: α\_i, lo scostamento di P dal punto p\_i lungo la normale n\_i. Posizioni e derivate dipendono da α in modo lineare, la curvatura in modo lineare dopo la linearizzazione.

```latex
\mathbf r_i=\mathbf p_i+\alpha_i\,\mathbf n_i
\quad\Longrightarrow\quad
\mathbf x=\mathbf p_x+\mathbf N_x\boldsymbol\alpha,\qquad
\mathbf y=\mathbf p_y+\mathbf N_y\boldsymbol\alpha,\qquad
\mathbf N_x=\operatorname{diag}(n_{x,i}),\;\;\mathbf N_y=\operatorname{diag}(n_{y,i})
```

La griglia di Zhang cambia solo questa riga: r\_i = p\_i + a\_i (q\_i − p\_i), con p\_i e q\_i punti dei due bordi e a\_i tra 0 e 1. Basta mettere q\_i − p\_i al posto di n\_i: tutte le formule seguenti restano uguali.

**Spline chiusa.** La linea passa per i punti r\_i con una spline cubica chiusa, con parametro t da 0 a 1 su ogni tratto (Zhang, eq. 13–19). Le derivate seconde nei nodi, m\_i, risolvono un sistema ciclico:

```latex
\mathbf r_{i+1}-2\mathbf r_i+\mathbf r_{i-1}=\tfrac16\left(\mathbf m_{i+1}+4\mathbf m_i+\mathbf m_{i-1}\right)
\;\;\Longrightarrow\;\;
\mathbf x''=\mathbf M\mathbf x,\quad \mathbf y''=\mathbf M\mathbf y,\qquad \mathbf M=\mathbf B^{-1}\mathbf C
```

B è ciclica tridiagonale con 4 sulla diagonale e 1 ai lati; C è ciclica tridiagonale con −12 sulla diagonale e 6 ai lati. Anche le derivate prime sono lineari nei punti; S è lo scorrimento ciclico, che mette nel nodo i il valore del nodo i+1:

```latex
\mathbf x'=\mathbf D_1\mathbf x,\qquad \mathbf y'=\mathbf D_1\mathbf y,\qquad \mathbf D_1=(\mathbf S-\mathbf I)-\left(\tfrac13\mathbf I+\tfrac16\mathbf S\right)\mathbf M
```

**Curvatura linearizzata.** La curvatura esatta nel nodo i è κ\_i = (x'\_i y''\_i − y'\_i x''\_i) / (x'\_i² + y'\_i²)^(3/2). Come in Heilmeier e Zhang, le derivate prime si fissano a quelle del riferimento (x̄', ȳ', calcolate con α = 0): così κ diventa lineare in α.

```latex
\boldsymbol\kappa\approx\boldsymbol\kappa_{\mathrm{ref}}+\mathbf E_\kappa\boldsymbol\alpha,\qquad
\boldsymbol\kappa_{\mathrm{ref}}=\mathbf Q_y\mathbf M\mathbf p_y-\mathbf Q_x\mathbf M\mathbf p_x,\qquad
\mathbf E_\kappa=\mathbf Q_y\mathbf M\mathbf N_y-\mathbf Q_x\mathbf M\mathbf N_x
```

```latex
\mathbf Q_x=\operatorname{diag}\!\left(\frac{\bar y'_i}{(\bar x_i'^2+\bar y_i'^2)^{3/2}}\right),\qquad
\mathbf Q_y=\operatorname{diag}\!\left(\frac{\bar x'_i}{(\bar x_i'^2+\bar y_i'^2)^{3/2}}\right)
```

L'approssimazione regge finché la direzione della linea resta vicina a quella del riferimento. L'errore che resta in ingresso e in uscita di curva lo corregge l'iterazione.

## Funzione obiettivo

La funzione obiettivo somma la curvatura al quadrato e, con peso ε, la distanza al quadrato tra nodi consecutivi. Entrambi i termini sono divisi per il loro valore sulla linea iniziale.

```latex
J(\boldsymbol\alpha)=\frac{J_\kappa(\boldsymbol\alpha)}{J_\kappa^{0}}+\varepsilon\,\frac{J_s(\boldsymbol\alpha)}{J_s^{0}},\qquad \varepsilon\ge 0
```

**Termine di curvatura** (Heilmeier, eq. 8–18; Zhang, eq. 9–21). È la somma dei quadrati della curvatura linearizzata, quindi esattamente quadratico in α:

```latex
J_\kappa=\sum_{i=1}^{N}\kappa_i^2=\left\lVert\boldsymbol\kappa_{\mathrm{ref}}+\mathbf E_\kappa\boldsymbol\alpha\right\rVert^2
```

**Termine di distanza** (Zhang, eq. 4–8). È la somma dei quadrati dei tratti tra nodi consecutivi. Con A = S − I, la differenza in avanti ciclica, è quadratico in α senza nessuna approssimazione:

```latex
J_s=\sum_{i=1}^{N}\lVert\mathbf r_{i+1}-\mathbf r_i\rVert^2=\lVert\mathbf A(\mathbf p_x+\mathbf N_x\boldsymbol\alpha)\rVert^2+\lVert\mathbf A(\mathbf p_y+\mathbf N_y\boldsymbol\alpha)\rVert^2
```

**Normalizzazione.** J\_κ⁰ e J\_s⁰ sono i valori dei due termini sul riferimento della prima iterazione (α = 0), calcolati una volta e tenuti fissi. Così all'inizio i due termini valgono 1, e ε non dipende da Δs né da N. Il peso di Zhang si ritrova come ε\_Zhang = ε · J\_κ⁰ / J\_s⁰.

**Forma QP.** Sviluppando i quadrati si ottiene un QP standard:

```latex
J=\tfrac12\,\boldsymbol\alpha^{\top}\mathbf H\boldsymbol\alpha+\mathbf f^{\top}\boldsymbol\alpha+\text{costante}
```

```latex
\mathbf H=\frac{2}{J_\kappa^0}\,\mathbf E_\kappa^{\top}\mathbf E_\kappa+\frac{2\varepsilon}{J_s^0}\left(\mathbf N_x^{\top}\mathbf A^{\top}\mathbf A\,\mathbf N_x+\mathbf N_y^{\top}\mathbf A^{\top}\mathbf A\,\mathbf N_y\right)
```

```latex
\mathbf f=\frac{2}{J_\kappa^0}\,\mathbf E_\kappa^{\top}\boldsymbol\kappa_{\mathrm{ref}}+\frac{2\varepsilon}{J_s^0}\left(\mathbf N_x^{\top}\mathbf A^{\top}\mathbf A\,\mathbf p_x+\mathbf N_y^{\top}\mathbf A^{\top}\mathbf A\,\mathbf p_y\right)
```

H è simmetrica e semidefinita positiva: il problema è convesso e il minimo è unico. Con ε = 0 coincide con la curvatura minima iterativa di Heilmeier, che è la prima soluzione da calcolare.

## Vincolo di pista con l'ingombro della vettura

Ogni nodo ha due limiti su α\_i, uno per bordo, che tengono tutto il rettangolo della vettura a una distanza w\_s,i dalla linea dei coni. È il vincolo di Heilmeier (eq. 3) con l'ingombro che dipende dall'orientamento come in Zhang (eq. 23–24), riscritto per il punto P al centro dell'asse posteriore.

**Geometria della vettura.** Rettangolo largo b. P sta sull'asse di simmetria, a distanza a\_f dal muso e a\_r dalla coda.

**Angolo con il bordo.** In ogni nodo γ\_L,i = ψ\_i − θ\_L,i e γ\_R,i = θ\_R,i − ψ\_i. L'angolo è positivo quando il muso punta verso quel bordo. Dalla seconda iterazione ψ\_i è la direzione della soluzione precedente, quindi quella che la vettura avrà davvero.

**Sporgenza laterale.** È la distanza tra P e lo spigolo più esterno del rettangolo, misurata perpendicolarmente al bordo:

```latex
e(\gamma)=\frac b2\cos\gamma+a_f\max(\sin\gamma,\,0)+a_r\max(-\sin\gamma,\,0)
```

Conta il muso quando la vettura punta verso il bordo, la coda quando se ne allontana. Con γ = 0 resta b/2, il valore di Heilmeier.

&#91;embedded content: ingombro riferito all'asse posteriore · 1 bordo\]

Il tratteggio n\_i è la normale della linea, inclinata di γ rispetto alla normale del bordo: per questo, nel limite su α, la distanza richiesta si divide per cos γ.

**Limiti su α.** P si muove lungo n\_i, che è inclinata di γ rispetto alla normale del bordo: un metro lungo n\_i avvicina P al bordo di cos γ metri. È il fattore |v\_i| / (n · v\_i) di Zhang. Imponendo una distanza perpendicolare di almeno e(γ) + w\_s,i:

```latex
\alpha_i\le w_{L,i}-\frac{e(\gamma_{L,i})+w_{s,i}}{\cos\gamma_{L,i}}=\alpha_{i,\max},\qquad
\alpha_i\ge -w_{R,i}+\frac{e(\gamma_{R,i})+w_{s,i}}{\cos\gamma_{R,i}}=\alpha_{i,\min}
```

Il termine da sottrarre si legge meglio così, per ciascun bordo:

```latex
\frac{e(\gamma)+w_s}{\cos\gamma}=\frac b2+a_f\max(\tan\gamma,\,0)+a_r\max(-\tan\gamma,\,0)+\frac{w_s}{\cos\gamma}
```

Con valori ipotetici b = 1,45 m e a\_f = 2,4 m, una vettura che punta di 15° verso il bordo perde a\_f tan γ ≈ 0,64 m di larghezza utile, oltre a b/2. All'interno di un QP gli angoli sono fissati dal riferimento: i limiti sono numeri e il vincolo resta lineare.

**Margine per nodo.** w\_s,i = r\_c + d\_map,i + d\_track,i: raggio della base del cono, incertezza di mappa e localizzazione, errore d'inseguimento del controllore. All'inizio è uguale in tutti i nodi; poi d\_track,i si ricava nodo per nodo dagli errori misurati in FSDS.

**Ipotesi e verifica.** La formula tratta il bordo come rettilineo lungo la vettura. All'esterno di una curva stretta il bordo è più vicino di così. Per questo, a convergenza, si controlla l'ingombro esatto (rettangolo contro i coni) e dove c'è contatto si aumenta w\_s,i e si ripete l'iterazione.

&#91;embedded content: ingombro in tornante · vettura in ingresso\]

In tornante P segue un arco concentrico ai bordi, quindi γ = 0 e il vincolo conta solo b/2 verso il bordo esterno. Il muso però sta a\_f più avanti, dove il bordo esterno ha già girato: lo spigolo anteriore esterno arriva ai coni anche con il margine lungo n\_i rispettato. È il caso che la verifica esatta deve trovare, alzando w\_s,i nei nodi del tornante.

## Vincolo di sterzo

In ogni nodo la curvatura della linea non può superare quella permessa dallo sterzo a 24°(?): |κ\_i| ≤ κ\_bound = 0,282 rad/m. La curvatura è quella linearizzata della funzione obiettivo, come in Heilmeier (eq. 20–26).

```latex
-\kappa_{\mathrm{bound}}\,\mathbf 1\;\le\;\boldsymbol\kappa_{\mathrm{ref}}+\mathbf E_\kappa\boldsymbol\alpha\;\le\;\kappa_{\mathrm{bound}}\,\mathbf 1,\qquad
\kappa_{\mathrm{bound}}=\frac{\tan\delta_{\max}}{L}=\frac{\tan 24^\circ}{1{,}58\ \mathrm m}=0{,}282\ \mathrm{rad/m}
```

Il riferimento all'asse posteriore rende il vincolo coerente. Nel modello cinematico a bicicletta, tan δ / L è proprio la curvatura del percorso del centro dell'asse posteriore.

Per ora il vincolo è rigido, come nei due paper. Se nei tornanti più stretti il QP non trova soluzione per il limite fisico dei 24°, si modificherà questo vincolo (vedi Punti aperti).

## Problema completo

Con ε e linea di riferimento fissati, il planner risolve questo QP convesso in N variabili:

```latex
\begin{aligned}
\min_{\boldsymbol\alpha\in\mathbb R^N}\;&\tfrac12\,\boldsymbol\alpha^{\top}\mathbf H\boldsymbol\alpha+\mathbf f^{\top}\boldsymbol\alpha\\
\text{s.t.}\;&\alpha_{i,\min}\le\alpha_i\le\alpha_{i,\max} &&i=1,\dots,N &&\text{pista con ingombro}\\
&-\kappa_{\mathrm{bound}}\le\kappa_{\mathrm{ref},i}+(\mathbf E_\kappa\boldsymbol\alpha)_i\le\kappa_{\mathrm{bound}} &&i=1,\dots,N &&\text{sterzo}
\end{aligned}
```

In forma standard i vincoli diventano E α ≤ k, con 4N righe:

```latex
\mathbf E=\begin{bmatrix}\mathbf I\\-\mathbf I\\\mathbf E_\kappa\\-\mathbf E_\kappa\end{bmatrix},\qquad
\mathbf k=\begin{bmatrix}\boldsymbol\alpha_{\max}\\-\boldsymbol\alpha_{\min}\\\kappa_{\mathrm{bound}}\mathbf 1-\boldsymbol\kappa_{\mathrm{ref}}\\\kappa_{\mathrm{bound}}\mathbf 1+\boldsymbol\kappa_{\mathrm{ref}}\end{bmatrix}
```

Con Δs = 0,5 m e un giro di 500 m, il massimo del regolamento, N = 1000. Il problema si risolve con un solver QP come OSQP, citato da Zhang, o quadprog.

## Iterazione

Il QP si ripete più volte per correggere l'errore della linearizzazione: a ogni passo il riferimento diventa la linea appena trovata (Heilmeier, sez. 3.4.2). Per ogni valore di ε:

1. **Avvio (k = 1).** Il riferimento è la centerline pre-trattata. Si calcolano J\_κ⁰ e J\_s⁰, che restano fissi.
2. **Costruzione.** Dal riferimento si ricavano n\_i, w\_L,i, w\_R,i, ψ\_i, γ\_L,i, γ\_R,i e le derivate x̄', ȳ'. Poi M, E\_κ, κ\_ref, H, f, α\_min e α\_max.
3. **Soluzione.** Si risolve il QP e si ottiene α\*.
4. **Smorzamento.** α̃ = c\_k α\*, con c\_1 = 1/3, c\_2 = 2/3 e c\_k = 1 dalla terza iterazione. Limita lo spostamento finché la linearizzazione è ancora poco accurata.
5. **Aggiornamento.** La nuova linea r\_i = p\_i + α̃\_i n\_i si ricampiona con una spline a passo Δs e diventa il riferimento k+1; larghezze e angoli si ricalcolano sulle nuove normali.
6. **Arresto.** Si confronta la curvatura della nuova linea calcolata in due modi: linearizzata lungo il vecchio riferimento e lungo la nuova linea stessa. Se la differenza massima Δκ è sotto 0,005 rad/m ci si ferma; altrimenti si torna al punto 2, fino a K\_max iterazioni.
7. **Verifica esatta.** Sulla linea finale si controllano la curvatura esatta della spline (|κ\_i| ≤ κ\_bound) e l'ingombro esatto contro i coni. Dove c'è contatto si aumenta w\_s,i e si riparte dal punto 2.

Zhang parte dal bordo interno e ripete 4 volte senza smorzamento. Qui si parte dalla centerline con lo smorzamento di Heilmeier, più stabile nei tornanti stretti delle piste FS.

## Profilo di velocità

Il planner non controlla la vettura, ma ha bisogno di una velocità per confrontare le linee. Il tempo sul giro T si stima sulla linea finale con il solver avanti-indietro di Heilmeier (sez. 3.5), con un'ellisse g-g:

```latex
\left(\frac{a_{x,i}}{a_{x,\max}}\right)^2+\left(\frac{v_i^2\,\kappa_i}{a_{y,\max}}\right)^2\le 1,\qquad
T=\sum_{i=1}^{N}\frac{2\,\Delta s_i}{v_i+v_{i+1}}
```

1. **Limite in curva.** v\_lim,i = min(v\_max, √(a\_y,max / |κ\_i|)).
2. **Passata in avanti.** v\_i+1² = min(v\_lim,i+1², v\_i² + 2 Δs\_i a\_acc,i), con a\_acc,i l'accelerazione longitudinale che l'ellisse lascia libera, limitata dalla trazione.
3. **Passata all'indietro.** v\_i² = min(v\_i², v\_i+1² + 2 Δs\_i a\_frn,i), con a\_frn,i la frenata che l'ellisse lascia libera.
4. **Pista chiusa.** Le passate fanno due volte il giro, così l'ultimo nodo si raccorda con il primo.

Δs\_i è la lunghezza del tratto i sulla linea finale e v\_i la velocità del punto P. All'inizio si usano i limiti prudenti (circa 0,4 g); con il g-g misurato si passa a limiti che dipendono dalla velocità. T serve solo a ordinare le linee: la scelta finale si fa in FSDS.

## Ricerca di ε

La prima soluzione usa ε = 0, la linea a curvatura minima. Poi si cerca il valore di ε che dà il giro più rapido e più sicuro con il vostro controllore.

1. **Base.** ε = 0: linea L₀, tempo stimato T(0), distanza minima dai coni.
2. **Griglia.** ε su scala logaritmica, per esempio 0 e da 10⁻² a 10³. Ci si aspetta che i valori utili siano anche ben sopra 1: J\_s cambia con α solo di pochi punti percentuali, mentre J\_κ può scendere molto. Per ogni ε si esegue tutta l'iterazione.
3. **Filtro.** Si scartano le linee che non passano la verifica esatta dell'ingombro. Delle altre si tengono le 3 con T più basso.
4. **Prova in FSDS.** Le 3 linee e L₀ girano con il vostro controllore nei giri dal 2 al 10, anche con rumore sulla posizione dei coni.
5. **Regola di scelta.** Tra le linee con zero coni toccati e distanza minima reale almeno pari a d\_min vince la più veloce. A parità vince quella con ε più piccolo, più vicina alla curvatura minima.
6. **ε della vettura.** Si ripete su piste FSDS, piste FSG passate e piste generate nei limiti del regolamento, e si fissa un ε unico. Con il g-g misurato la ricerca va ripetuta: nei test di Zhang il valore migliore di ε scende quando i limiti di accelerazione salgono (Fig. 9).

## Uscite e metriche di validazione

Il planner pubblica una linea chiusa, a passo costante Δs, nel frame della mappa, riferita al centro dell'asse posteriore.

Nel nodo ROS (`global_node`) il calcolo parte quando `rrt_node` segnala la fine del giro 1 (`std_msgs/Bool` su `/planning/lap_completed`). Il nodo pubblica su `/planning/global_trajectory` un `nav_msgs/Path` con i soli x\_i, y\_i, orientazione identità e il primo punto ripetuto in fondo per indicare che il path è chiuso; lo ripubblica a 2 Hz. Gli altri campi della tabella vanno nel log del nodo. Se la linea non supera le verifiche (centerline non chiusa, QP impossibile, contatto, κ oltre κ\_bound), il nodo non pubblica nulla e registra il motivo.

| Campo | Unità | Note |
| --- | --- | --- |
| s\_i | m | ascissa lungo la linea finale |
| x\_i, y\_i | m | posizione di P |
| ψ\_i | rad | direzione della linea |
| κ\_i | rad/m | curvatura esatta della spline |
| v\_i, a\_x,i | m/s, m/s² | dal solver avanti-indietro, indicativi |
| w\_s,i e distanza minima dai coni | m | per diagnostica |
| ε, Δs, iterazioni, T | – | dati della soluzione |

Se serve la linea del baricentro: x\_G = x\_P + l\_r cos ψ, y\_G = y\_P + l\_r sin ψ.

| Metrica | Dove si misura | Obiettivo |
| --- | --- | --- |
| Iterazioni e Δκ finale | planner | Δκ < 0,005 rad/m entro K\_max |
| Curvatura massima: max(abs κ\_i) / κ\_bound | planner, curvatura esatta | ≤ 1 |
| Distanza minima ingombro–coni | planner, verifica esatta | ≥ w\_s,i in ogni nodo |
| Tempo di calcolo | planner | da misurare sulla vettura |
| T(ε) | solver avanti-indietro | serve solo a ordinare |
| Tempo sul giro, giri 2–10 | FSDS con il controllore | il più basso |
| Coni toccati | FSDS, anche con rumore sui coni | zero |
| Distanza minima reale e quota di giro sotto soglia | FSDS, dalla posa vera | ≥ d\_min |
| Errore laterale per nodo | FSDS | aggiorna d\_track,i |

## Punti aperti

Lo schema è fissato; restano da decidere i numeri che dipendono dalla vettura e dalle prove.

- [ ] Misurare b, a\_f e a\_r della vettura.
- [ ] Verificare che 24° sia l'angolo reale alla ruota e misurare il diametro di sterzata, da confrontare con i 9 m minimi del regolamento.
- [ ] Fissare i limiti g-g prudenti iniziali e v\_max.
- [ ] Scegliere Δs definitivo: il più grande per cui la linea non cambia dimezzandolo.
- [ ] Definire r\_c, d\_map e la soglia d\_min della prova in FSDS.
- [ ] Se il vincolo di sterzo rende il QP impossibile in un tornante: decidere come rilassarlo (per esempio con una variabile di slack penalizzata).
- [ ] Se le normali si incrociano nonostante la lisciatura: passare alla griglia di Zhang.

## Fonti

- Heilmeier A., Wischnewski A., Hermansdorfer L., Betz J., Lienkamp M., Lohmann B., [Minimum curvature trajectory planning and control for an autonomous race car](https://doi.org/10.1080/00423114.2019.1631455), Vehicle System Dynamics 58(10), 2020: sez. 3.4 (QP, eq. 2–26), 3.5 (profilo di velocità), 4.3 (normali che si incrociano).
- Zhang D., Yuan Y., Zhu F., [Global minimum time trajectory planning considering curvature and distance for track racing](https://doi.org/10.1038/s41598-025-21211-2), Scientific Reports 15, 37264, 2025: eq. 2–24 e Fig. 9.
- [Formula Student Rules 2026 v1.0](https://www.formulastudent.de/fileadmin/user_upload/all/2026/rules/FS-Rules_2026_v1.0.pdf): D1.1.10 (diametro di sterzata), D8.1 e D8.3 (trackdrive).
- [Formula Student Driverless Specification 2026 v1.1](https://www.formulastudent.de/fileadmin/user_upload/all/2026/rules/FS_Driverless_Specification_2026_v1.1.pdf): DS 1.1 (distanza tra i coni).
- Codice TUM [global\_racetrajectory\_optimization](https://github.com/TUMFTM/global_racetrajectory_optimization), riferimento per la curvatura minima iterativa.
- Report del local planner RRT\*: passo, sterzo massimo, distanza asse posteriore–baricentro.
