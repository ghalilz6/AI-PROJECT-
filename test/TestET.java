mport lejos.hardware.Button;
import lejos.hardware.lcd.LCD;
import lejos.robotics.Color;
import lejos.robotics.SampleProvider;
import lejos.utility.Delay;

// Classe de tests du robot.
// Un menu (HAUT/BAS pour choisir, ENTER pour lancer, ESCAPE pour quitter) donne accès
// aux tests des capteurs et aux tests du match, étape par étape puis en entier.
// Le robot est initialisé une seule fois : on peut enchaîner les tests sans relancer.
// On part du principe que les pinces sont fermées au début de chaque test.
public class TestET {

	// Durée d'une manche (ms).
	static final long DUREE_MANCHE_MS = 5 * 60 * 1000;
	// Durée d'une manche de qualification (2 min 30) et de tournoi (5 min).
	static final long DUREE_QUALIF_MS = 150 * 1000;
	static final long DUREE_TOURNOI_MS = 5 * 60 * 1000;
	// Enchaînement : on s'arrête après ce nombre de recherches ratées d'affilée (plus de palet trouvé).
	static final int ECHECS_MAX_ENCHAINEMENT = 2;

	static final String[] TESTS = {
			"Ultrason",        // 0
			"Couleur",         // 1
			"Toucher",         // 2
			"Calibrer couleur",// 3
			"Palet 360",       // 4
			"360 + but",       // 5
			"Enchainement",    // 6
			"Scan objets",     // 7
			"Profil brut",     // 8
			"Palet tournoi",   // 9
			"Tournoi 1v1",     // 10
			"Homolog. but",    // 11
			"Homolog. centre", // 12
			"Premier palet",   // 13
			"Depot en-but",    // 14
			"Retour lig. noire",// 15
			"Viser palet",     // 16
			"Cycle 1 palet",   // 17
			"Match 5 min" };   // 18

	// Vrai pendant le test "Match 5 min" : le chrono arrête le robot à la fin de la manche.
	static volatile boolean mancheEnCours = false;

	// Initialise le robot une seule fois, puis affiche le menu des tests en boucle.
	public static void main(String[] args) {
		LCD.clear();
		LCD.drawString("Initialisation...", 0, 2);
		Fonctionnalite f = new Fonctionnalite();
		if (!f.capteur.estCalibre()) {
			LCD.drawString("Couleurs non", 0, 3);
			LCD.drawString("calibrees", 0, 4);
			Delay.msDelay(1500);
		}

		while (true) {
			int choix = menu("TESTS", TESTS);
			if (choix < 0) {
				return;
			}
			LCD.clear();
			f.moteur.setCap(0); // chaque test démarre face au but adverse
			switch (choix) {
			case 0: testUltrason(f); break;
			case 1: testCouleur(f); break;
			case 2: testToucher(f); break;
			case 3: testCalibrerCouleurs(f); break;
			case 4: testPalet360(f); break;
			case 5: test360EtBut(f); break;
			case 6: testEnchainement(f); break;
			case 7: testScanObjets(f); break;
			case 8: testProfilBrut(f); break;
			case 9: testPaletTournoi(f); break;
			case 10: testTournoi(f); break;
			case 11: testHomologationBut(f); break;
			case 12: testHomologationCentre(f); break;
			case 13: testPremierPalet(f); break;
			case 14: testDepot(f); break;
			case 15: testRetourLigneNoire(f); break;
			case 16: testViserPalet(f); break;
			case 17: testCycleUnPalet(f); break;
			case 18: testMatch(f); break;
			default: break;
			}
		}
	}

	// ==================== Tests des capteurs ====================

	// Affiche en continu la distance mesurée par l'ultrason.
	public static void testUltrason(Fonctionnalite f) {
		SampleProvider ultrason = f.capteur.getUltrason().getDistanceMode();
		float[] mesure = new float[ultrason.sampleSize()];
		while (!Button.ESCAPE.isDown()) {
			ultrason.fetchSample(mesure, 0);
			LCD.drawString("Distance :      ", 0, 2);
			if (Float.isInfinite(mesure[0])) {
				LCD.drawString("rien vu         ", 0, 3);
			} else {
				LCD.drawString((int) (mesure[0] * 100) + " cm          ", 0, 3);
			}
			LCD.drawString("ESCAPE = menu", 0, 6);
			Delay.msDelay(100);
		}
	}

	// Affiche en continu la couleur reconnue (calibrée si possible) et les valeurs RGB brutes.
	public static void testCouleur(Fonctionnalite f) {
		while (!Button.ESCAPE.isDown()) {
			int id = f.capteur.lireCouleur();
			LCD.drawString(f.capteur.estCalibre() ? "Calibre" : "NON calibre", 0, 0);
			LCD.drawString("Couleur :       ", 0, 2);
			LCD.drawString(nomCouleur(id) + "           ", 0, 3);
			if (f.capteur.estCalibre()) {
				float[] m = f.capteur.lireRGB();
				LCD.drawString("R" + (int) (m[0] * 1000) + " G" + (int) (m[1] * 1000) + " B" + (int) (m[2] * 1000) + "     ", 0, 4);
			}
			LCD.drawString("ESCAPE = menu", 0, 6);
			Delay.msDelay(100);
		}
	}

	// Affiche l'état du capteur tactile (mettre un palet dans la pince pour vérifier qu'il appuie).
	public static void testToucher(Fonctionnalite f) {
		SampleProvider toucher = f.capteur.getTouche().getTouchMode();
		float[] mesure = new float[toucher.sampleSize()];
		while (!Button.ESCAPE.isDown()) {
			toucher.fetchSample(mesure, 0);
			LCD.drawString("Toucher :       ", 0, 2);
			LCD.drawString(mesure[0] > 0.5f ? "APPUYE          " : "relache         ", 0, 3);
			LCD.drawString("ESCAPE = menu", 0, 6);
			Delay.msDelay(50);
		}
	}

	// Calibration : on pose le capteur sur chaque couleur de la table (bien au milieu de la ligne),
	// ENTER mesure, et à la fin les références sont sauvegardées sur la brique (couleurs.txt).
	// À refaire si l'éclairage ou la table change (ex. le jour de la compétition).
	public static void testCalibrerCouleurs(Fonctionnalite f) {
		String[] noms = Capteur.NOMS_COULEURS;
		float[][] references = new float[noms.length][];
		for (int i = 0; i < noms.length; i++) {
			LCD.clear();
			LCD.drawString("Capteur sur :", 0, 1);
			LCD.drawString(noms[i], 0, 2);
			LCD.drawString("(milieu de ligne)", 0, 3);
			LCD.drawString("ENTER = mesurer", 0, 5);
			LCD.drawString("ESCAPE = annuler", 0, 6);
			attendreRelache();
			int bouton = Button.waitForAnyPress();
			if (bouton == Button.ID_ESCAPE) {
				return;
			}
			references[i] = f.capteur.lireRGBMoyen(20);
			LCD.drawString("R" + (int) (references[i][0] * 1000) + " G" + (int) (references[i][1] * 1000) + " B"
					+ (int) (references[i][2] * 1000) + "     ", 0, 4);
			Delay.msDelay(700);
		}
		f.capteur.setReferences(references);
		LCD.clear();
		LCD.drawString(f.capteur.sauverCalibration() ? "Calibration OK" : "Non sauvegardee", 0, 2);
		LCD.drawString("ENTER = menu", 0, 6);
		attendreTouche(Button.ID_ENTER);
	}

	// ==================== Tests du match ====================

	// Fait un 360, va vers le palet le plus proche, le saisit et referme les pinces.
	public static void testPalet360(Fonctionnalite f) {
		if (!preparer("Robot n'importe ou", "palet a 30-90 cm", "pinces fermees")) {
			return;
		}
		long debut = System.currentTimeMillis();
		boolean ok = f.chercherEtAttraperPalet();
		finTest(ok ? "OK : palet saisi" : "RATE", debut);
	}

	// 360 + but : prend le palet le plus proche, se remet face au but adverse et va le déposer.
	public static void test360EtBut(Fonctionnalite f) {
		if (!preparer("Robot face mur", "but adverse", "pinces fermees", "palets derriere")) {
			return;
		}
		long debut = System.currentTimeMillis();
		f.demarrerChrono();
		boolean ok = f.chercherEtMarquerPalet();
		finTest(ok ? "OK si palet en-but" : "RATE : pas pris", debut);
	}

	// Enchaînement d'une manche : premier palet, puis 360 + but en boucle, jusqu'à ne plus trouver de palet
	// (ECHECS_MAX_ENCHAINEMENT recherches ratées d'affilée) ou jusqu'à la fin de la manche (arrêt automatique).
	// Durée au choix : HAUT = qualif (2 min 30), BAS = tournoi (5 min).
	public static void testEnchainement(final Fonctionnalite f) {
		LCD.clear();
		LCD.drawString("DUREE DE MANCHE", 0, 0);
		LCD.drawString("HAUT : qualif 2m30", 0, 2);
		LCD.drawString("BAS  : tournoi 5m", 0, 3);
		LCD.drawString("ESC  : annuler", 0, 5);
		attendreRelache();
		int bouton;
		do {
			bouton = Button.waitForAnyPress();
		} while (bouton != Button.ID_UP && bouton != Button.ID_DOWN && bouton != Button.ID_ESCAPE);
		if (bouton == Button.ID_ESCAPE) {
			return;
		}
		final long duree = bouton == Button.ID_UP ? DUREE_QUALIF_MS : DUREE_TOURNOI_MS;

		if (!preparer("Robot sur R", "face but adverse", "pinces fermees", "palets places", duree == DUREE_QUALIF_MS ? "Qualif 2m30" : "Tournoi 5 min")) {
			return;
		}
		final long debut = System.currentTimeMillis();
		f.demarrerChrono();
		mancheEnCours = true;

		// chrono : à la fin de la manche, on arrête le robot et on affiche le bilan
		Thread chrono = new Thread() {
			@Override
			public void run() {
				while (mancheEnCours && System.currentTimeMillis() - debut < duree) {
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

		// 2) puis 360 + but en boucle
		int echecsDAffilee = 0;
		while (mancheEnCours && System.currentTimeMillis() - debut < duree && echecsDAffilee < ECHECS_MAX_ENCHAINEMENT) {
			if (f.chercherEtMarquerPalet()) {
				echecsDAffilee = 0;
			} else {
				echecsDAffilee++;
				// raté : on revient face au but sur la ligne blanche (et on lâche ce qu'on tient peut-être)
				// pour que le prochain 360 parte de la bonne position
				f.reprendreCapInitial();
				f.alignerFaceAuMur();
				f.deposerPaletSurLigneBut();
			}
		}

		mancheEnCours = false;
		LCD.clear();
		afficherBilan(f, debut);
		System.out.println("ENTER = menu");
		attendreTouche(Button.ID_ENTER);
	}

	// Un seul 360 + saisie en version tournoi (évite le robot adverse).
	public static void testPaletTournoi(Fonctionnalite f) {
		if (!preparer("1 palet + robot", "adverse derriere", "le robot doit", "prendre le palet")) {
			return;
		}
		long debut = System.currentTimeMillis();
		boolean ok = f.chercherEtAttraperPaletTournoi();
		finTest(ok ? "Palet saisi" : (f.robotDetecte ? "Robot evite" : "Rien pris"), debut);
	}

	// Tournoi 1v1 (5 min) : comme Enchainement, mais chaque recherche utilise la version tournoi
	// (objet trop large ou qui bouge = robot adverse, jamais visé). Enchainement reste inchangé.
	public static void testTournoi(final Fonctionnalite f) {
		final long duree = DUREE_TOURNOI_MS;

		if (!preparer("Robot sur R", "face but adverse", "pinces fermees", "palets places", "Tournoi 1v1 5min")) {
			return;
		}
		final long debut = System.currentTimeMillis();
		f.demarrerChrono();
		mancheEnCours = true;

		// chrono : à la fin de la manche, on arrête le robot et on affiche le bilan
		Thread chrono = new Thread() {
			@Override
			public void run() {
				while (mancheEnCours && System.currentTimeMillis() - debut < duree) {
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

		// 2) puis 360 + but en boucle, version tournoi (évite le robot adverse)
		int echecsDAffilee = 0;
		while (mancheEnCours && System.currentTimeMillis() - debut < duree && echecsDAffilee < ECHECS_MAX_ENCHAINEMENT) {
			if (f.chercherEtMarquerPaletTournoi()) {
				echecsDAffilee = 0;
			} else if (f.robotDetecte) {
				// c'était le robot adverse : pas un échec, on attend un peu et on refait un 360
				Delay.msDelay(1000);
			} else {
				echecsDAffilee++;
				// raté : on revient face au but sur la ligne blanche (et on lâche ce qu'on tient peut-être)
				// pour que le prochain 360 parte de la bonne position
				f.reprendreCapInitial();
				f.alignerFaceAuMur();
				f.deposerPaletSurLigneBut();
			}
		}

		mancheEnCours = false;
		LCD.clear();
		afficherBilan(f, debut);
		System.out.println("ENTER = menu");
		attendreTouche(Button.ID_ENTER);
	}

	// Diagnostic : 360 puis liste des objets vus (direction, distance, largeur). Le robot ne va vers rien.
	public static void testScanObjets(Fonctionnalite f) {
		if (!preparer("Objets autour", "(palets, robot)", "le robot tourne", "puis s'arrete")) {
			return;
		}
		f.scannerEtAfficherObjets();
		System.out.println("ENTER = menu");
		attendreTouche(Button.ID_ENTER);
	}

	// Diagnostic : 360 puis distance la plus courte par tranche de 10°, sans calcul d'objet.
	// Page 1 : 0 à 170°, page 2 : 180 à 350° (angle depuis la direction de départ, positif = gauche).
	// Chaque ligne : angle de début, puis 3 tranches de 10° ("-" = rien vu). Un bouton pour changer de page.
	public static void testProfilBrut(Fonctionnalite f) {
		if (!preparer("Mesures brutes", "tous les 10 deg", "le robot tourne", "puis s'arrete")) {
			return;
		}
		float[] t = f.profilBrutParTranche();
		for (int page = 0; page < 2; page++) {
			LCD.clear();
			for (int ligne = 0; ligne < 6; ligne++) {
				int premiere = page * 18 + ligne * 3;
				StringBuilder sb = new StringBuilder();
				sb.append(premiere * 10).append(":");
				for (int k = 0; k < 3; k++) {
					float d = t[premiere + k];
					sb.append(" ").append(Float.isInfinite(d) ? "-" : String.valueOf((int) d));
				}
				LCD.drawString(sb.toString(), 0, ligne);
			}
			LCD.drawString(page == 0 ? "bouton = page 2" : "ENTER = menu", 0, 7);
			if (page == 0) {
				attendreRelache();
				Button.waitForAnyPress();
			} else {
				attendreTouche(Button.ID_ENTER);
			}
		}
	}

	// Homologation option 1 : départ -> dans l'en-but adverse en moins de 3 min.
	public static void testHomologationBut(Fonctionnalite f) {
		if (!preparer("Robot sur R", "face but adverse", "OK si dans en-but", "adverse < 3 min")) {
			return;
		}
		long debut = System.currentTimeMillis();
		f.homologationBut();
		finTest("Robot dans en-but ?", debut);
	}

	// Homologation option 2 : palet du centre -> déposé dans l'en-but adverse en moins de 3 min.
	public static void testHomologationCentre(Fonctionnalite f) {
		if (!preparer("Robot sur R", "face but adverse", "1 palet au centre", "(croisement noir)")) {
			return;
		}
		long debut = System.currentTimeMillis();
		f.demarrerChrono();
		boolean ok = f.homologationPaletCentre();
		finTest(ok ? "OK si palet dans en-but" : "RATE : palet pas pris", debut);
	}

	// Premier palet : le plus vite possible (bonus +3 et départage).
	public static void testPremierPalet(Fonctionnalite f) {
		if (!preparer("Robot sur R", "face but adverse", "palet 60 cm devant", "+ autres palets")) {
			return;
		}
		long debut = System.currentTimeMillis();
		f.demarrerChrono();
		f.marquerPremierPalet();
		finTest(f.nbPalets == 1 ? "OK : 1 palet marque" : "RATE : pas de palet", debut);
	}

	// Dépôt : le palet doit finir entièrement derrière la ligne blanche adverse.
	public static void testDepot(Fonctionnalite f) {
		if (!preparer("Palet DANS pince", "pinces fermees", "face but adverse", "a 50-150 cm du but")) {
			return;
		}
		long debut = System.currentTimeMillis();
		f.deposerPaletSurLigneBut();
		finTest("Palet passe ligne ?", debut);
	}

	// Recalage après un but : le robot doit finir sur la ligne noire, tourné vers notre camp.
	public static void testRetourLigneNoire(Fonctionnalite f) {
		if (!preparer("Robot devant", "en-but adverse", "face mur adverse", "decale du milieu")) {
			return;
		}
		long debut = System.currentTimeMillis();
		f.rejoindreLigneNoire();
		finTest("Sur noir, vers nous?", debut);
	}

	// Visée : depuis la ligne noire près du but adverse, attrape un palet de la ligne la plus proche.
	public static void testViserPalet(Fonctionnalite f) {
		if (!preparer("Sur ligne noire", "pres but adverse", "tourne vers nous", "palets lig. proche")) {
			return;
		}
		f.moteur.setCap(180); // le robot regarde notre camp
		long debut = System.currentTimeMillis();
		boolean ok = f.viserEtAttraperPalet();
		finTest(ok ? "OK : palet saisi" : "RATE", debut);
	}

	// Cycle complet d'un palet : recalage, visée, saisie, dépôt.
	public static void testCycleUnPalet(Fonctionnalite f) {
		if (!preparer("Robot devant", "en-but adverse", "face mur adverse", "palets lig. proche")) {
			return;
		}
		long debut = System.currentTimeMillis();
		f.demarrerChrono();
		f.rejoindreLigneNoire();
		f.moteur.avancer(-10);
		boolean ok = f.viserEtAttraperPalet();
		if (ok) {
			f.reprendreCapInitial();
			f.deposerPaletSurLigneBut();
		}
		finTest(ok ? "OK si palet en-but" : "RATE : pas pris", debut);
	}

	// Match complet sur une manche : stratégie entière, arrêt automatique à 5 min,
	// puis affichage du nombre de palets, du temps du premier palet et du score estimé.
	public static void testMatch(final Fonctionnalite f) {
		if (!preparer("Robot sur R", "face but adverse", "9 palets places", "Arret auto a 5 min")) {
			return;
		}
		final long debut = System.currentTimeMillis();
		f.demarrerChrono();
		mancheEnCours = true;

		Thread chrono = new Thread() {
			@Override
			public void run() {
				while (mancheEnCours && System.currentTimeMillis() - debut < DUREE_MANCHE_MS) {
					Delay.msDelay(100);
				}
				if (!mancheEnCours) {
					return; // la stratégie s'est terminée avant la fin (ESCAPE en défense)
				}
				// fin de manche : on arrête le robot et on bloque toute nouvelle commande
				LCD.clear();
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

		f.marquerTroisPremiersPalets();
		f.marquerPaletsLigneCentrale();
		f.jouerDefense(); // se termine avec ESCAPE (ou par le chrono)

		mancheEnCours = false;
		LCD.clear();
		afficherBilan(f, debut);
		System.out.println("ENTER = menu");
		attendreTouche(Button.ID_ENTER);
	}

	// ==================== Outils d'affichage ====================

	// Affiche le bilan d'une manche : palets, temps du premier palet, score estimé (sans l'adversaire).
	private static void afficherBilan(Fonctionnalite f, long debut) {
		long duree = (System.currentTimeMillis() - debut) / 1000;
		int score = f.nbPalets * 5 + (f.nbPalets > 0 ? 3 : 0);
		System.out.println("Palets : " + f.nbPalets);
		System.out.println("1er palet: " + (f.tempsPremierPaletMs < 0 ? "-" : (f.tempsPremierPaletMs / 1000) + " s"));
		System.out.println("Score est.: " + score);
		System.out.println("Duree : " + duree + " s");
	}

	// Affiche la mise en place du test ; renvoie true si on lance (ENTER), false si on annule (ESCAPE).
	private static boolean preparer(String... lignes) {
		LCD.clear();
		LCD.drawString("MISE EN PLACE", 0, 0);
		for (int i = 0; i < lignes.length && i < 5; i++) {
			LCD.drawString(lignes[i], 0, i + 1);
		}
		LCD.drawString("ENTER go ESC annul", 0, 7);
		attendreRelache();
		int bouton;
		do {
			bouton = Button.waitForAnyPress();
		} while (bouton != Button.ID_ENTER && bouton != Button.ID_ESCAPE);
		LCD.clear();
		return bouton == Button.ID_ENTER;
	}

	// Affiche le résultat et la durée du test, puis attend ENTER pour revenir au menu.
	private static void finTest(String resultat, long debut) {
		System.out.println(resultat);
		System.out.println("Temps : " + (System.currentTimeMillis() - debut) / 1000.0 + " s");
		System.out.println("ENTER = menu");
		attendreTouche(Button.ID_ENTER);
	}

	// Menu : HAUT/BAS pour choisir, ENTER pour valider. Renvoie l'indice choisi, -1 si ESCAPE.
	private static int menu(String titre, String[] choix) {
		int selection = 0;
		while (true) {
			LCD.clear();
			LCD.drawString(titre, 0, 0);
			int debut = Math.max(0, Math.min(selection - 3, choix.length - 7));
			for (int i = 0; i < 7 && debut + i < choix.length; i++) {
				int k = debut + i;
				LCD.drawString((k == selection ? ">" : " ") + choix[k], 0, i + 1);
			}
			attendreRelache();
			int bouton = Button.waitForAnyPress();
			if (bouton == Button.ID_UP) {
				selection = (selection + choix.length - 1) % choix.length;
			} else if (bouton == Button.ID_DOWN) {
				selection = (selection + 1) % choix.length;
			} else if (bouton == Button.ID_ENTER) {
				return selection;
			} else if (bouton == Button.ID_ESCAPE) {
				return -1;
			}
		}
	}

	// Attend que tous les boutons soient relâchés (évite qu'un appui serve deux fois).
	private static void attendreRelache() {
		while (Button.getButtons() != 0) {
			Delay.msDelay(20);
		}
	}

	private static void attendreTouche(int idBouton) {
		attendreRelache();
		while (Button.waitForAnyPress() != idBouton) {
			// on ignore les autres boutons
		}
	}

	private static String nomCouleur(int id) {
		switch (id) {
		case Color.RED: return "ROUGE";
		case Color.GREEN: return "VERT";
		case Color.BLUE: return "BLEU";
		case Color.YELLOW: return "JAUNE";
		case Color.WHITE: return "BLANC";
		case Color.BLACK: return "NOIR";
		case Color.GRAY: return "GRIS (fond)";
		case Color.BROWN: return "MARRON";
		default: return "AUTRE (" + id + ")";
		}
	}
}
