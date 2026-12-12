import katex from "katex";
import "katex/dist/katex.min.css";
import { ESTIMATOR_KINDS } from "../estimation/kinds";

/**
 * The "theory" pane, beside the left column: what the filters estimate, the
 * models they share, and how each filter works, with the equations.
 *
 * Every equation here is the one in the code (models/motion.ts,
 * models/lidar.ts and each filter's file); change one, change both.
 *
 * Text is HTML with maths between $…$ (inline) or $$…$$ (on a line of its
 * own), written in TeX and drawn by KaTeX.
 */

interface Page {
  /** the tab's label */
  tab: string;
  /** a filter's id, for its colour */
  filter?: string;
  html: string;
}

const MODELS = String.raw`
<h3>The state</h3>
<p>Every filter estimates the same six numbers:</p>
$$\mathbf{x} = \begin{bmatrix} x & y & \theta & b_g & k & e_s \end{bmatrix}^\top$$
<ul>
  <li>$x, y$: where the car's centre of mass is [m]; $\theta$: its heading [rad, anticlockwise from east].</li>
  <li>$b_g$: the yaw gyro's bias [rad/s]. Left alone, it turns into a heading error that grows with time.</li>
  <li>$k$: the speed scale, what to multiply the wheel speed by to get the true speed (about 1; a tyre a little
    small or large makes it 0.99 or 1.01). Left alone, it turns into a distance error that grows with every metre.</li>
  <li>$e_s$: the slide error, how far the motion model's sideways speed is off [m/s].</li>
</ul>
<p>Speed is not in the state: the wheel speed sensors measure it 100 times a second, so it is an input.</p>

<h3>The inputs</h3>
$$\mathbf{u} = \begin{bmatrix} \omega_g & v_w & a_x & a_y & a_z \end{bmatrix}^\top$$
<p>The yaw gyro $\omega_g$, the mean speed of the two rear wheels $v_w$, and the accelerometer forward, sideways and
up. All arrive at 100 Hz; each step of $\Delta t = 0.01$ s uses their average over the step.</p>

<h3>The motion model</h3>
<p>Where the state goes in one step, $\mathbf{x}' = f(\mathbf{x}, \mathbf{u})$:</p>
$$\omega = \omega_g - b_g, \qquad v = k\, v_w$$
$$v_y = \omega\, l_r - v \tan\alpha_r + e_s$$
<p>The sideways speed $v_y$: the rear axle moves along the rear tyres' direction of travel, which is straight ahead but
for their slip angle $\alpha_r$; the centre of mass, $l_r$ ahead of the axle, also swings out at $\omega l_r$ as the
car turns; and $e_s$ is what the slip angle gets wrong. Then, with the heading halfway through the step,
$\bar\theta = \theta + \tfrac12 \omega \Delta t$:</p>
$$\begin{aligned}
x' &= x + (v \cos\bar\theta - v_y \sin\bar\theta)\,\Delta t \\
y' &= y + (v \sin\bar\theta + v_y \cos\bar\theta)\,\Delta t \\
\theta' &= \theta + \omega\,\Delta t \\
b_g' &= b_g, \qquad k' = k \\
e_s' &= e^{-\Delta t/\tau}\, e_s, \qquad \tau = 0.5\ \text{s}
\end{aligned}$$

<h3>The rear slip angle</h3>
<p>Worked out from the accelerometer with the car's own tyre data. The rear tyres must give their share of the
sideways force, and the most they can give is the grip times the load on them, a little less per newton the harder
they are loaded ($s(N_r)$, load sensitivity). The load comes from what presses the car into the road, what braking
shifts onto the rear, and the downforce:</p>
$$N_r = \frac{m\,(a_z\, l_f + a_x\, h)}{L} + D_r\, v^2$$
$$\eta = \frac{m\,|a_y|\, l_f / L}{\mu\, N_r\, s(N_r)}, \qquad \alpha_r = \operatorname{sign}(a_y)\; g^{-1}(\eta)$$
<p>$\eta$ is the share of the rear grip in use, and $g$ the tyre curve (force as a share of the peak against slip
angle), read backwards. Below about 85% of the grip this gets the sideways speed to 0.1–0.35 m/s; near the limit the
curve is flat, so a little more force takes a lot more slip, and errors of several m/s are common.</p>

<h3>How the uncertainty grows</h3>
<p>Through the model's derivatives $F = \partial f / \partial \mathbf{x}$ and $G = \partial f / \partial \mathbf{u}$:</p>
$$P' = F P F^\top + Q$$
$$\begin{aligned}
Q = {} & G \,\operatorname{diag}\!\big(\sigma_\omega^2, \sigma_v^2, \sigma_a^2, \sigma_a^2, \sigma_a^2\big)\, G^\top \\
& + \operatorname{diag}\!\big(0, 0, 0,\ q_b \Delta t,\ 0,\ \sigma_s(\eta)^2 (1 - e^{-2\Delta t/\tau})\big)
\end{aligned}$$
<p>The sensors' noise pushed through the model, the gyro bias's slow random walk $q_b$, and what keeps the slide
error stirred up to the spread $\sigma_s(\eta)$: about 0.1 m/s in gentle corners, 3.5 m/s at the limit. So the filters
trust the model on the straights and lean on the lidar at the limit.</p>

<h3>The lidar model</h3>
<p>360 beams a turn, 10 turns a second. The lidar sits $l_m$ ahead of the centre of mass at
$\mathbf{p} = (x, y) + l_m (\cos\theta, \sin\theta)$, and beam $i$ points along
$\mathbf{d}_i = \big(\cos(\theta + i\,\Delta\phi),\ \sin(\theta + i\,\Delta\phi)\big)$. Cast against the map, it hits a
wall whose line is $\{\mathbf{q} : \mathbf{n} \cdot \mathbf{q} = c\}$, so it should read</p>
$$h_i(\mathbf{x}) = \frac{c - \mathbf{n} \cdot \mathbf{p}}{\mathbf{n} \cdot \mathbf{d}_i},
  \qquad z_i = h_i(\mathbf{x}) + \varepsilon_i, \quad \varepsilon_i \sim \mathcal{N}(0, R)$$
<p>with $R = \sigma_r^2 + \sigma_{\text{map}}^2$, the lidar's noise and the map's error. Its derivatives, the row $H_i$
the EKF needs:</p>
$$\frac{\partial h_i}{\partial (x, y)} = -\frac{\mathbf{n}^\top}{\mathbf{n} \cdot \mathbf{d}_i}, \qquad
  \frac{\partial h_i}{\partial \theta} = -\frac{\mathbf{n} \cdot \partial_\theta \mathbf{p}
  + h_i\, \mathbf{n} \cdot \partial_\theta \mathbf{d}_i}{\mathbf{n} \cdot \mathbf{d}_i}$$
<p>The biases don't change what the lidar sees, so their entries are 0: the lidar learns about them only through how
they move the pose.</p>

<h3>What every lidar filter shares</h3>
<ul>
  <li>About 36 of the 360 beams per scan, evenly spaced, starting one further on each scan.</li>
  <li>Beams grazing a wall ($|\mathbf{n} \cdot \mathbf{d}_i| < 0.25$, past about 75°) are skipped: there the range
    changes too fast with the heading.</li>
  <li>The gate: a beam more than 3σ from what was expected, $\nu_i^2 > 3^2 S_i$, has probably hit a different wall,
    and is rejected.</li>
  <li>If more than half the beams are rejected, the filter is surer than it should be: it widens its uncertainty and
    tries the scan again (up to 3 times).</li>
</ul>
`;

const DEAD_RECKONING = String.raw`
<p>The baseline: integrate the gyro and the wheel speeds, and never look at the lidar.</p>
<h3>Predict (100 Hz)</h3>
$$\hat{\mathbf{x}} \leftarrow f(\hat{\mathbf{x}}, \mathbf{u}), \qquad P \leftarrow F P F^\top + Q$$
<p>That's all: there is no correct step. It tracks its uncertainty exactly as the EKF does between scans, so its 3σ
ellipse grows for ever.</p>
<h3>Why it drifts</h3>
<p>Its biases stay at their starting guesses, since nothing ever corrects them. A gyro bias error $\delta b_g$ turns
into a heading error that grows with time, and that into a sideways position error that grows with the distance
driven; a speed scale error $\delta k$ into a distance error:</p>
$$\delta\theta(t) \approx -\delta b_g\, t, \qquad \delta s \approx \delta k \cdot \text{distance}$$
<p>A lap of Spa is 7 km, so a tyre 0.1% off is 7 m along the track by the end of the lap. Every other filter has to
beat this.</p>
`;

const EKF = String.raw`
<p>Extended Kalman filter: the estimate is a Gaussian, a mean $\hat{\mathbf{x}}$ and covariance $P$, and every
nonlinear model is replaced by its tangent at the estimate.</p>
<h3>Predict (100 Hz)</h3>
<p>The same as dead reckoning:</p>
$$\hat{\mathbf{x}} \leftarrow f(\hat{\mathbf{x}}, \mathbf{u}), \qquad P \leftarrow F P F^\top + Q$$
<h3>Correct (10 Hz, every lidar scan)</h3>
<p>All the beams are linearised once, at the pose before the scan, $\bar{\mathbf{x}}$. Then one beam at a time:</p>
$$\begin{aligned}
\nu_i &= z_i - \big(h_i(\bar{\mathbf{x}}) + H_i(\hat{\mathbf{x}} - \bar{\mathbf{x}})\big) \\
S_i &= H_i P H_i^\top + R \\
K_i &= P H_i^\top / S_i \\
\hat{\mathbf{x}} &\leftarrow \hat{\mathbf{x}} + K_i\, \nu_i \\
P &\leftarrow (I - K_i H_i)\, P\, (I - K_i H_i)^\top + K_i R K_i^\top
\end{aligned}$$
<p>The innovation $\nu_i$ is how surprised the filter is by the beam, $S_i$ how surprised it should be, and the
gain $K_i$ how much to move each state for it. The last line is the Joseph form: it keeps $P$ symmetric and positive even with rounding. Moving each beam's
expected range along by $H_i(\hat{\mathbf{x}} - \bar{\mathbf{x}})$, what earlier beams did to the mean, gives the same
answer as one update with all the beams at once, without inverting a 36 × 36 matrix.</p>
<h3>What it can and can't see</h3>
<p>The lidar sees only walls, so a scan pins down what walls can: the distance to each side and the heading relative
to them. On a straight, how far along the car is stays unknown, and the ellipse stretches along the track until the
next corner.</p>
<p>Its weakness is the tangent: if the uncertainty is wide enough that the model bends within it (a beam close to
grazing, the heading turning the direction of travel), the straight-line approximation is wrong, and the filter can be
confidently wrong.</p>
`;

const UKF = String.raw`
<p>Unscented Kalman filter: a Gaussian too, but it never takes a derivative. It picks a handful of
<em>sigma points</em> that have the estimate's mean and covariance, pushes each through the real, curved model, and
takes the mean and covariance of where they land. That is accurate to the second order where the EKF's tangent is only
to the first.</p>
<h3>Sigma points</h3>
<p>For an $n$-dimensional Gaussian, $2n + 1$ points: the mean, and a pair either side of it along each column of
$\sqrt{P}$ (its Cholesky factor):</p>
$$\boldsymbol{\chi}_0 = \hat{\mathbf{x}}, \qquad
  \boldsymbol{\chi}_{\pm j} = \hat{\mathbf{x}} \pm \sqrt{n + \lambda}\,\big[\sqrt{P}\,\big]_j$$
$$\begin{gathered}
W^m_0 = \frac{\lambda}{n + \lambda}, \qquad W^c_0 = W^m_0 + 1 - \alpha^2 + \beta \\
W_{\pm j} = \frac{1}{2(n + \lambda)}, \qquad \lambda = \alpha^2 (n + \kappa) - n
\end{gathered}$$
<p>Here $\alpha = 1$, $\beta = 2$, $\kappa = 0$, so $\lambda = 0$ and the points sit $\sqrt{n}$ standard deviations
out.</p>
<h3>Predict (100 Hz)</h3>
<p>The sigma points are spread over the state and the five inputs' noise together ($n = 6 + 5 = 11$, so 23 points),
and each is moved with its own perturbed inputs:</p>
$$\begin{aligned}
\boldsymbol{\chi}'_j &= f(\boldsymbol{\chi}^x_j,\ \mathbf{u} + \boldsymbol{\chi}^u_j) \\
\hat{\mathbf{x}} &= \textstyle\sum_j W^m_j \boldsymbol{\chi}'_j \\
P &= \textstyle\sum_j W^c_j (\boldsymbol{\chi}'_j - \hat{\mathbf{x}})(\boldsymbol{\chi}'_j - \hat{\mathbf{x}})^\top + Q_{\text{drift}}
\end{aligned}$$
<p>$Q_{\text{drift}}$ is the gyro bias's and slide error's own drift, which no input carries.</p>
<h3>Correct (10 Hz, every lidar scan)</h3>
<p>13 sigma points over the state; from each one's pose, the ranges the chosen beams should read,
$\mathbf{Z}_j = h(\boldsymbol{\chi}_j)$. Then all the beams at once:</p>
$$\begin{aligned}
\hat{\mathbf{z}} &= \textstyle\sum_j W^m_j \mathbf{Z}_j \\
S &= \textstyle\sum_j W^c_j (\mathbf{Z}_j - \hat{\mathbf{z}})(\mathbf{Z}_j - \hat{\mathbf{z}})^\top + R\,I \\
P_{xz} &= \textstyle\sum_j W^c_j (\boldsymbol{\chi}_j - \hat{\mathbf{x}})(\mathbf{Z}_j - \hat{\mathbf{z}})^\top
\end{aligned}$$
$$\begin{aligned}
K &= P_{xz} S^{-1} \\
\hat{\mathbf{x}} &\leftarrow \hat{\mathbf{x}} + K(\mathbf{z} - \hat{\mathbf{z}}) \\
P &\leftarrow P - K S K^\top
\end{aligned}$$
<p>Headings are averaged and subtracted the short way round. A beam is only used if every sigma point sees a wall
along it, and none grazes one: otherwise points could land on different walls.</p>
`;

const PARTICLE_FILTER = String.raw`
<p>Instead of a mean and a covariance, a cloud of $N = 500$ particles: each a complete guess at the state, each with a
weight saying how well it has explained the scans so far. No derivatives and no Gaussian: a cloud can bend round a
corner or split in two.</p>
<h3>Predict (100 Hz)</h3>
<p>Every particle is moved by the motion model with its own random draw of the inputs' noise, and of the drifting
states':</p>
$$\mathbf{x}^{(p)} \leftarrow f\big(\mathbf{x}^{(p)},\ \mathbf{u} + \boldsymbol{\delta}^{(p)}\big) + \mathbf{w}^{(p)},
  \qquad \boldsymbol{\delta}^{(p)} \sim \mathcal{N}(0, \Sigma_u)$$
<p>so the cloud spreads the way the uncertainty grows.</p>
<h3>Correct (10 Hz, every lidar scan)</h3>
<p>Each particle's weight is multiplied by how likely the scan is from its pose, the chosen beams cast from there:</p>
$$w^{(p)} \leftarrow w^{(p)} \exp\!\Big(-\frac{1}{2} \sum_i \frac{\big(z_i - h_i(\mathbf{x}^{(p)})\big)^2}{R}\Big)$$
<p>and the weights are scaled to add up to 1. A particle that sees no wall where the lidar did counts as $3\sigma$ off on that beam.</p>
<h3>Tempering</h3>
<p>When the cloud is wide and the lidar sharp, the whole likelihood at once would put all the weight on the one or two
particles that happen to be nearest. So it is taken in stages: each time, only the power $\beta$ of it that leaves half
the particles effective, then resample, cast again and take the next part (up to 10 stages):</p>
$$w^{(p)} \leftarrow w^{(p)}\, \ell^{(p)\,\beta}, \qquad \beta \text{ such that } N_{\text{eff}} \ge N/2$$
<h3>Resampling</h3>
$$N_{\text{eff}} = \frac{1}{\sum_p \big(w^{(p)}\big)^2}$$
<p>When $N_{\text{eff}}$ falls below half the particles, a new cloud is drawn from the old in proportion to weight
(systematic resampling): good guesses are copied, bad ones dropped, and the weights reset to $1/N$. Copies are then
nudged apart (Liu and West's roughening), keeping the cloud's mean $\bar{\mathbf{x}}$ and covariance $P$:</p>
$$\begin{gathered}
\mathbf{x}^{(p)} \leftarrow \bar{\mathbf{x}} + a\,(\mathbf{x}^{(p)} - \bar{\mathbf{x}}) + h \sqrt{P}\, \boldsymbol{\epsilon} \\
a = \sqrt{1 - h^2}, \quad h = 0.5, \quad \boldsymbol{\epsilon} \sim \mathcal{N}(0, I)
\end{gathered}$$
<p>Without it, the biases, which no noise moves, would end up a single value, right or wrong.</p>
<h3>The estimate</h3>
$$\hat{\mathbf{x}} = \sum_p w^{(p)} \mathbf{x}^{(p)}, \qquad
  P = \sum_p w^{(p)} (\mathbf{x}^{(p)} - \hat{\mathbf{x}})(\mathbf{x}^{(p)} - \hat{\mathbf{x}})^\top$$
`;

const PAGES: Page[] = [
  { tab: "models", html: MODELS },
  { tab: "dead reckoning", filter: "deadReckoning", html: DEAD_RECKONING },
  { tab: "EKF", filter: "ekf", html: EKF },
  { tab: "UKF", filter: "ukf", html: UKF },
  { tab: "particle filter", filter: "pf", html: PARTICLE_FILTER },
];

/** `html` with its $…$ and $$…$$ drawn as maths. */
function withMaths(html: string): string {
  return html.replace(/\$\$([\s\S]+?)\$\$|\$([^$]+?)\$/g, (_, display?: string, inline?: string) =>
    katex.renderToString((display ?? inline)!, { displayMode: display !== undefined, throwOnError: false }));
}

export class TheoryPane {
  readonly element: HTMLElement;
  private readonly body: HTMLElement;
  private readonly tabs: HTMLButtonElement[] = [];
  /** each page, drawn the first time it is shown */
  private readonly drawn = new Map<number, string>();

  /** `onClose`: after the pane's own close button hides it */
  constructor(container: HTMLElement, onClose: () => void) {
    this.element = document.createElement("div");
    this.element.className = "theory";
    const head = document.createElement("div");
    head.className = "theory-head";
    const title = document.createElement("span");
    title.textContent = "how the filters work";
    const close = document.createElement("button");
    close.className = "theory-close";
    close.textContent = "×";
    close.setAttribute("aria-label", "close");
    close.addEventListener("click", () => {
      this.element.style.display = "none";
      onClose();
    });
    head.append(title, close);

    const tabRow = document.createElement("div");
    tabRow.className = "theory-tabs";
    tabRow.setAttribute("role", "tablist");
    PAGES.forEach((page, i) => {
      const tab = document.createElement("button");
      tab.textContent = page.tab;
      tab.setAttribute("role", "tab");
      if (page.filter) tab.style.setProperty("--filter", ESTIMATOR_KINDS.find((k) => k.id === page.filter)!.color);
      tab.addEventListener("click", () => this.show(i));
      tabRow.appendChild(tab);
      this.tabs.push(tab);
    });

    this.body = document.createElement("div");
    this.body.className = "theory-body";
    this.body.setAttribute("role", "tabpanel");
    this.element.append(head, tabRow, this.body);
    container.appendChild(this.element);
    this.show(0);
  }

  /** Show page `i`. */
  show(i: number): void {
    this.tabs.forEach((t, j) => {
      t.classList.toggle("on", i === j);
      t.setAttribute("aria-selected", String(i === j));
    });
    let html = this.drawn.get(i);
    if (html === undefined) {
      html = withMaths(PAGES[i].html);
      this.drawn.set(i, html);
    }
    this.body.innerHTML = html;
    this.body.scrollTop = 0;
  }
}
