import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.IOException;
import java.io.PrintWriter;
import lejos.hardware.port.Port;
import lejos.hardware.port.SensorPort;
import lejos.hardware.sensor.EV3ColorSensor;
import lejos.hardware.sensor.EV3TouchSensor;
import lejos.hardware.sensor.EV3UltrasonicSensor;
import lejos.robotics.Color;
import lejos.robotics.SampleProvider;
import lejos.utility.Delay;

// La classe Capteur : crée et donne accès aux capteurs du robot.
// Ports : toucher = S2, couleur = S3, ultrason = S4.
//
// Couleurs : getColorID() de leJOS confond certaines couleurs de la table
// (jaune -> marron, vert/bleu -> noir). On mesure donc les couleurs en RGB
// et on les compare à des références mesurées sur la vraie table (calibration,
// sauvegardée sur la brique dans le fichier couleurs.txt).
public class Capteur {

	// Couleurs reconnues après calibration (même ordre que NOMS_COULEURS et que le fichier).
	public static final int[] COULEURS_CALIBREES = { Color.WHITE, Color.BLACK, Color.GRAY, Color.RED, Color.YELLOW,
			Color.GREEN, Color.BLUE };
	// Noms affichés pendant la calibration.
	public static final String[] NOMS_COULEURS = { "BLANC", "NOIR", "GRIS (fond)", "ROUGE", "JAUNE", "VERT", "BLEU" };
	// Fichier de calibration sur la brique (dans le dossier du programme).
	static final String FICHIER_CALIBRATION = "couleurs.txt";

	// Port de l'ultrason : à changer ici si on le branche ailleurs (SensorPort.S1, S2, S3 ou S4).
	static final Port PORT_ULTRASON = SensorPort.S4;

	private EV3UltrasonicSensor ultrason;
	private EV3TouchSensor touche;
	private EV3ColorSensor couleur;

	private SampleProvider rgb;
	private float[] mesureRgb;
	private float[][] references; // references[i] = {r, g, b} de COULEURS_CALIBREES[i], null si pas calibré

	// Constructeur : crée les trois capteurs une seule fois et charge la calibration des couleurs si elle existe.
	public Capteur() {
		ultrason = creerUltrason();
		touche = new EV3TouchSensor(SensorPort.S2);
		couleur = creerCouleur();
		rgb = modeRGB();
		mesureRgb = new float[rgb.sampleSize()];
		chargerCalibration();
	}

	// Démarrage rapide : thread qui crée couleur + ultrason pendant que le robot roule déjà.
	private Thread initEnFond = null;
	// Démarrage rapide : la couleur est prête (l'ultrason peut encore être en cours de création).
	private volatile boolean couleurPrete = false;

	// Démarrage rapide (match) : seul le tactile est créé tout de suite (il sert dès le premier palet) ;
	// la couleur puis l'ultrason sont créés en parallèle, pendant que le robot avance.
	// Toute méthode qui en a besoin attend automatiquement qu'ils soient prêts.
	// rapide : false = constructeur normal (tout est créé avant de rendre la main)
	public Capteur(boolean rapide) {
		if (!rapide) {
			ultrason = creerUltrason();
			touche = new EV3TouchSensor(SensorPort.S2);
			couleur = creerCouleur();
			rgb = modeRGB();
			mesureRgb = new float[rgb.sampleSize()];
			chargerCalibration();
			return;
		}
		touche = new EV3TouchSensor(SensorPort.S2);
		initEnFond = new Thread() {
			@Override
			public void run() {
				try {
					couleur = creerCouleur(); // la couleur d'abord : elle sert pour la ligne blanche du 1er palet
					rgb = modeRGB();
					mesureRgb = new float[rgb.sampleSize()];
					chargerCalibration();
				} finally {
					couleurPrete = true; // la ligne blanche n'attend plus l'ultrason (c'était la pause de 2-3 s)
				}
				ultrason = creerUltrason();
			}
		};
		initEnFond.setDaemon(true);
		initEnFond.start();
	}

	// Attend seulement que la COULEUR soit prête (pas l'ultrason). Rien à faire en démarrage normal.
	private void attendreCouleur() {
		while (initEnFond != null && !couleurPrete) {
			Delay.msDelay(5);
		}
	}

	// Attend la fin de la création des capteurs en parallèle (rien à faire en démarrage normal).
	private void attendreInit() {
		Thread t = initEnFond;
		if (t != null) {
			try {
				t.join();
			} catch (InterruptedException e) {
				// on continue
			}
			initEnFond = null;
		}
	}

	// Crée l'ultrason (S4). Un capteur EV3 resté bloqué (par exemple après un plantage)
	// répond parfois "Invalid sensor mode" : on réessaie alors quelques fois. Aucun délai si tout va bien.
	private static EV3UltrasonicSensor creerUltrason() {
		for (int essai = 1; essai <= 5; essai++) {
			try {
				return new EV3UltrasonicSensor(PORT_ULTRASON);
			} catch (RuntimeException e) {
				System.out.println("Ultrason S4 essai " + essai);
				Delay.msDelay(300);
			}
		}
		throw new IllegalStateException("Ultrason S4 bloque : eteindre/rallumer la brique");
	}

	// Crée le capteur de couleur (S3), même principe que creerUltrason().
	private static EV3ColorSensor creerCouleur() {
		for (int essai = 1; essai <= 5; essai++) {
			try {
				return new EV3ColorSensor(SensorPort.S3);
			} catch (RuntimeException e) {
				System.out.println("Couleur S3 essai " + essai);
				Delay.msDelay(300);
			}
		}
		throw new IllegalStateException("Couleur S3 bloque : eteindre/rallumer la brique");
	}

	// Met le capteur de couleur en mode RGB. Le capteur EV3 refuse parfois le changement de mode
	// ("Invalid sensor mode") : on réessaie alors quelques fois (0,2 s), sinon le programme plantait.
	private SampleProvider modeRGB() {
		for (int essai = 1; essai <= 5; essai++) {
			try {
				return couleur.getRGBMode();
			} catch (RuntimeException e) {
				Delay.msDelay(200);
			}
		}
		throw new IllegalStateException("Couleur S3 ne repond pas : rebrancher le cable");
	}

	public EV3TouchSensor getTouche() {
		return touche;
	}

	public EV3UltrasonicSensor getUltrason() {
		attendreInit();
		return ultrason;
	}

	public EV3ColorSensor getCouleur() {
		attendreCouleur();
		return couleur;
	}

	// Mesure la distance entre le capteur et le prochain obstacle, en cm (Infinity si rien n'est vu).
	public float echantillon() {
		attendreInit();
		SampleProvider sp = ultrason.getDistanceMode();
		float[] sample = new float[sp.sampleSize()];
		sp.fetchSample(sample, 0);
		return sample[0] * 100;
	}

	// ---------- Couleurs ----------

	// Lit une mesure RGB (3 valeurs entre 0 et 1) ; renvoie une copie.
	public float[] lireRGB() {
		attendreCouleur();
		rgb.fetchSample(mesureRgb, 0);
		return new float[] { mesureRgb[0], mesureRgb[1], mesureRgb[2] };
	}

	// Lit n mesures RGB en restant immobile et renvoie leur moyenne (pour la calibration).
	public float[] lireRGBMoyen(int n) {
		attendreCouleur();
		float[] somme = new float[3];
		for (int i = 0; i < n; i++) {
			float[] m = lireRGB();
			for (int c = 0; c < 3; c++) {
				somme[c] += m[c];
			}
			try {
				Thread.sleep(10);
			} catch (InterruptedException e) {
				// on continue
			}
		}
		for (int c = 0; c < 3; c++) {
			somme[c] /= n;
		}
		return somme;
	}

	public boolean estCalibre() {
		attendreCouleur();
		return references != null;
	}

	// Renvoie la couleur vue (constantes lejos.robotics.Color : WHITE, BLACK, GRAY pour le fond, RED...).
	// Avec calibration : la référence la plus proche en RGB. Sans calibration : getColorID() de leJOS.
	public int lireCouleur() {
		attendreCouleur();
		try {
			if (references == null) {
				return couleur.getColorID();
			}
			rgb.fetchSample(mesureRgb, 0);
		} catch (IllegalArgumentException e) {
			return Color.NONE; // lecture ratée ("Invalid sensor mode") : on ne plante pas, on relira au tour suivant
		}
		int meilleure = 0;
		double distanceMin = Double.MAX_VALUE;
		for (int i = 0; i < references.length; i++) {
			double dr = mesureRgb[0] - references[i][0];
			double dg = mesureRgb[1] - references[i][1];
			double db = mesureRgb[2] - references[i][2];
			double d = dr * dr + dg * dg + db * db;
			if (d < distanceMin) {
				distanceMin = d;
				meilleure = i;
			}
		}
		return COULEURS_CALIBREES[meilleure];
	}

	// Remplace les références (une ligne {r, g, b} par couleur de COULEURS_CALIBREES).
	public void setReferences(float[][] nouvellesReferences) {
		attendreCouleur();
		references = nouvellesReferences;
	}

	// Sauvegarde les références dans couleurs.txt sur la brique.
	public boolean sauverCalibration() {
		attendreCouleur();
		if (references == null) {
			return false;
		}
		try (PrintWriter sortie = new PrintWriter(new File(FICHIER_CALIBRATION))) {
			for (float[] ref : references) {
				sortie.println(ref[0] + " " + ref[1] + " " + ref[2]);
			}
			return true;
		} catch (IOException e) {
			System.out.println("Sauvegarde impossible");
			return false;
		}
	}

	// Charge couleurs.txt s'il existe et est complet ; sinon on reste sans calibration.
	private void chargerCalibration() {
		File fichier = new File(FICHIER_CALIBRATION);
		if (!fichier.exists()) {
			return;
		}
		float[][] lues = new float[COULEURS_CALIBREES.length][3];
		try (BufferedReader entree = new BufferedReader(new FileReader(fichier))) {
			for (int i = 0; i < lues.length; i++) {
				String[] valeurs = entree.readLine().trim().split(" ");
				for (int c = 0; c < 3; c++) {
					lues[i][c] = Float.parseFloat(valeurs[c]);
				}
			}
			references = lues;
		} catch (Exception e) {
			System.out.println("couleurs.txt invalide");
			references = null;
		}
	}
}
