import lejos.hardware.Battery;
import lejos.hardware.Button;
import lejos.hardware.lcd.LCD;
import lejos.utility.Delay;

// Programme de match du robot E.T (celui utilisé en compétition).
// Lancement à distance depuis Eclipse : Run As > LeJOS EV3 Program (aucun bouton à appuyer).
// Avant de lancer : robot sur la ligne blanche de notre camp (position R), face au but adverse,
// pinces fermées.
//
// Déroulement d'une manche :
// 1) premier palet marqué le plus vite possible (Fonctionnalite.marquerPremierPalet) ;
// 2) après un but, le robot est sur la ligne blanche adverse : au lieu d'un 360, il regarde
// seulement derrière lui (plus rapide). S'il ne voit rien, il avance de AVANCE_RECHERCHE_CM
// vers notre camp et regarde encore (DEPLACEMENTS_MAX fois au plus), puis refait un 360 ;
// 3) quand il tient un palet, il se tourne face au but grâce à son orientation réelle
// (odométrie des roues), sans balayer le mur, et va le déposer ;
// 4) s'il rate une recherche, il revient se recaler sur la ligne blanche adverse ; après
// ECHECS_MAX recherches ratées d'affilée, ou à la fin du chrono (DUREE_MS), il s'arrête
// et affiche le bilan (palets, temps du premier palet, score estimé, batterie).
public class Match {

	static final long DUREE_MS = 150 * 1000;
	static final int ECHECS_MAX = 2;
	static volatile boolean mancheEnCours = false;
	// Rien vu derrière : le robot recule dans le terrain de cette distance (cm) et regarde à nouveau.
	static final double AVANCE_RECHERCHE_CM = 40; // 70 : arrivait à ~50 cm des palets du milieu,
	// ceux des côtés étaient alors à ~45° (bord de la zone visée) -> mal captés. 40 : vus à ~80 cm, vers 30°
	// Nombre maximum de déplacements avant de refaire un 360.
	static final int DEPLACEMENTS_MAX = 5; // 5 x 40 cm + 1 m de portée = tout le terrain
	// Après un déplacement, le robot est au milieu du terrain : balayage plus court (±60° au lieu de ±90°).
	static final int DEMI_REGARD_APRES_DEPLACEMENT_DEG = 60;
	// Après un déplacement, palets plus loin : visée fine sur ±40° (comme le 360 validé) au lieu de ±25°.
	static final int DEMI_VISEE_APRES_DEPLACEMENT_DEG = 40;

	// Joue une manche entière dès le lancement, puis affiche le bilan.
	public static void main(String[] args) {
		LCD.clear();
		LCD.drawString("Initialisation...", 0, 2);
		final Fonctionnalite f = new Fonctionnalite(true); // démarrage rapide : capteurs créés pendant que le robot roule
		f.moteur.setCap(0); // départ face au but adverse
		LCD.clear();
		LCD.drawString("MATCH", 0, 0);
		LCD.drawString("Pile " + Battery.getVoltage() + "V", 0, 1);
		LCD.drawString("Vmax " + (int) Moteur.vitesseLineaireMax() + " cm/s", 0, 2);

		final long debut = System.currentTimeMillis();
		f.demarrerChrono();
		mancheEnCours = true;

		Thread chrono = new Thread() {
			@Override
			public void run() {
				while (mancheEnCours && System.currentTimeMillis() - debut < DUREE_MS) {
					Delay.msDelay(100);
				}
				if (!mancheEnCours) {
					return;
				}
				LCD.clear();
				System.out.println("FIN DE MANCHE");
				afficherBilan(f, debut);
				System.out.println("ESCAPE = quitter");
				while (!Button.ESCAPE.isDown()) {
					f.moteur.stop();
					Delay.msDelay(10);
				}
				System.exit(0);
			}
		};
		chrono.setDaemon(true);
		chrono.start();

		// 1) premier palet (version validée 13,9 s)
		f.marquerPremierPalet();
		boolean vientDeMarquer = true;

		// 2) puis : regard derrière juste après un but, 360 sinon
		int echecsDAffilee = 0;
		while (mancheEnCours && System.currentTimeMillis() - debut < DUREE_MS && echecsDAffilee < ECHECS_MAX) {
			boolean marque;
			if (vientDeMarquer) {
				marque = chercherDerriereEnAvancant(f, debut);
				if (!marque && !f.paletVuDerriere) {
					// toujours rien après les déplacements : on fait un 360 d'ici (pas un échec)
					vientDeMarquer = false;
					continue;
				}
			} else {
				marque = f.chercherEtMarquerPalet();
			}
			if (marque) {
				echecsDAffilee = 0;
				vientDeMarquer = true;
			} else {
				echecsDAffilee++;
				vientDeMarquer = false;
				f.reprendreCapInitial();
				f.alignerFaceAuMur();
				f.deposerPaletSurLigneBut();
				vientDeMarquer = true; // de retour sur la ligne blanche : on regarde derrière
			}
		}

		mancheEnCours = false;
		LCD.clear();
		afficherBilan(f, debut);
		System.out.println("ESCAPE = quitter");
		while (!Button.ESCAPE.isDown()) {
			Delay.msDelay(50);
		}
	}

	// Regarde derrière ; si rien n'est vu, se tourne vers notre camp (cap 180), avance de
	// AVANCE_RECHERCHE_CM et regarde de nouveau, jusqu'à DEPLACEMENTS_MAX fois.
	// Sans danger : "rien vu" veut dire aucun objet à moins d'1 m dans cette direction.
	// Renvoie true si un palet a été marqué (f.paletVuDerriere dit si un palet a été vu puis raté)
	private static boolean chercherDerriereEnAvancant(Fonctionnalite f, long debut) {
		for (int pas = 0; pas <= DEPLACEMENTS_MAX; pas++) {
			if (!mancheEnCours || System.currentTimeMillis() - debut >= DUREE_MS) {
				return false;
			}
			if (pas > 0) {
				System.out.println("Rien vu: j'avance");
				f.moteur.tourner(normaliserAngle(180 - f.moteur.getCap()));
				f.moteur.avancer(AVANCE_RECHERCHE_CM);
			}
			boolean marque = pas == 0
					? f.chercherDerriereEtMarquerPalet(Fonctionnalite.DEMI_REGARD_DERRIERE_DEG)
					: f.chercherDerriereEtMarquerPalet(DEMI_REGARD_APRES_DEPLACEMENT_DEG, DEMI_VISEE_APRES_DEPLACEMENT_DEG);
			if (marque) {
				return true;
			}
			if (f.paletVuDerriere) {
				return false; // palet vu mais raté
			}
		}
		return false;
	}

	private static double normaliserAngle(double angle) {
		angle = angle % 360;
		if (angle > 180) {
			angle -= 360;
		} else if (angle <= -180) {
			angle += 360;
		}
		return angle;
	}

	private static void afficherBilan(Fonctionnalite f, long debut) {
		long duree = (System.currentTimeMillis() - debut) / 1000;
		int score = f.nbPalets * 5 + (f.nbPalets > 0 ? 3 : 0);
		System.out.println("Palets : " + f.nbPalets);
		System.out.println("1er palet: " + (f.tempsPremierPaletMs < 0 ? "-" : (f.tempsPremierPaletMs / 1000) + " s"));
		System.out.println("Score est.: " + score);
		System.out.println("Duree : " + duree + " s");
		System.out.println("Pile: " + Battery.getVoltage() + "V");
		System.out.println("Vmax: " + (int) Moteur.vitesseLineaireMax() + "cm/s");
	}
}
