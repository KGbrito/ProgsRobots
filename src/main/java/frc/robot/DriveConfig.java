package frc.robot;

import java.util.Arrays;

public final class DriveConfig {
    private DriveConfig() {}

    // CAN IDs e inversões da V8 confirmados pela equipe.
    public static final boolean HARDWARE_CONFIRMADO = true;
    public static final int LIDER_ESQUERDO = 10;
    public static final int SEGUIDOR_ESQUERDO = 11;
    public static final int LIDER_DIREITO = 5;
    public static final int SEGUIDOR_DIREITO = 3;
    public static final boolean ESQUERDO_INVERTIDO = false;
    public static final boolean DIREITO_INVERTIDO = true;
    // Os seguidores acompanham a polaridade do respectivo líder.
    public static final boolean SEGUIDOR_ESQUERDO_INVERTE_LIDER = false;
    public static final boolean SEGUIDOR_DIREITO_INVERTE_LIDER = false;

    public static final int PORTA_CONTROLE = 0;
    public static final double ZONA_MORTA = 0.08;
    public static final double LIMITE_NORMAL = 0.40;
    public static final double LIMITE_TURBO = 0.60;
    public static final double SINAL_AVANCO = -1.0;
    public static final double SINAL_GIRO = -1.0;
    public static final int LIMITE_CORRENTE_AMPERES = 40;

    public static boolean canInitializeHardware() {
        int[] ids = {LIDER_ESQUERDO, SEGUIDOR_ESQUERDO, LIDER_DIREITO, SEGUIDOR_DIREITO};
        return HARDWARE_CONFIRMADO
            && Arrays.stream(ids).allMatch(id -> id >= 0 && id <= 62)
            && Arrays.stream(ids).distinct().count() == ids.length;
    }
}
