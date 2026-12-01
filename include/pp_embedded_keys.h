#pragma once
// ===========================================================================
// ProtoPirate - keys compiled into the firmware (ship-with-firmware keystore)
// ===========================================================================
//
// WHAT THIS IS
//   Keys built into the firmware and loaded at boot, so key-fob next-code works
//   without the operator putting a file on the SD card. The SD file
//   (/DATA/KEYS/keeloq_mfcodes.txt) and the app's add-key screen still add on top.
//
// WHERE THESE CAME FROM
//   The full decrypted KeeLoq manufacturer "learning" keystore from the Valkyrie
//   (FoxFW) firmware - keeloq_mfcodes (decrypted on-device) merged with the
//   keeloq_mfcodes_user additions and the keys that already shipped here.
//
// LEARNING FIELD
//   Raw Flipper/Valkyrie KeeLoq learning-type number. keeloq::LearningType
//   implements 0=UNKNOWN 1=SIMPLE 2=NORMAL 4=MAGIC_XOR1 6/7/8=MAGIC_SERIAL1/2/3.
//   Other values (3 SECURE, 5 FAAC, 9, 10 KINGGATES, 11 JAROLIFT, 12 ERREKA,
//   13 PUJOL, 14 AERF, 15 JCM1G, 16 JCM_GEN2, 17 STAGNOLI, 18/19 TELCOMA) are a
//   manufacturer-specific learning the cipher does not yet implement; the key is
//   still stored and the decoder's default path tries simple/normal variants.
//
// AUTHORIZED TESTING ONLY. Keys let the reader recover a fob's counter and build
// the next rolling code. Only use keys for fobs and vehicles you own or are
// permitted to test, and follow your local laws.

#include <cstdint>

// Learning-type shorthands (kept for hand-added entries / back-compat).
#define PP_UNKNOWN        0
#define PP_SIMPLE         1
#define PP_NORMAL         2
#define PP_MAGIC_XOR1     4
#define PP_MAGIC_SERIAL1  6
#define PP_MAGIC_SERIAL2  7
#define PP_MAGIC_SERIAL3  8

struct PpEmbeddedKey {
    const char* name;
    uint64_t    key;
    uint8_t     learning;
};

// 385 unique (name,key,learning) entries, merged & deduped from the Valkyrie
// keystore. learning = raw Flipper KeeLoq type (see note above).
static const PpEmbeddedKey PP_EMBEDDED_KEELOQ_KEYS[] = {
    { "AERF_Collbaix", 0x0AD64C69A0BBC55Bull,  0 },  // UNKNOWN
    { "AERF_Collbaix", 0x0AD64C69A0BBC55Bull, 14 },  // AERF
    { "AERF_Hy_dom", 0x0ED64C69E0BBC55Bull,  0 },  // UNKNOWN
    { "AERF_Hy_dom", 0x0ED64C69E0BBC55Bull, 14 },  // AERF
    { "AERF_Hydom", 0x00C91296E6CEC02Dull,  0 },  // UNKNOWN
    { "AERF_Hydom", 0x00C91296E6CEC02Dull, 14 },  // AERF
    { "AERF_Medva", 0x10D64C6901BBC55Bull,  0 },  // UNKNOWN
    { "AERF_Medva", 0xD613E65EF7393D7Dull,  0 },  // UNKNOWN
    { "AERF_Medva", 0x10D64C6901BBC55Bull, 14 },  // AERF
    { "AERF_Medva", 0xD613E65EF7393D7Dull, 14 },  // AERF
    { "AERF_Motorgate", 0x4FD64C69F4BBC55Bull,  0 },  // UNKNOWN
    { "AERF_Motorgate", 0x4FD64C69F4BBC55Bull, 14 },  // AERF
    { "AERF_Otros", 0x00D64C6900BBC55Bull,  0 },  // UNKNOWN
    { "AERF_Otros", 0x00D64C6900BBC55Bull, 14 },  // AERF
    { "AERF_Sabutom", 0x17D64C6971BBC55Bull,  0 },  // UNKNOWN
    { "AERF_Sabutom", 0xD0B13FE0F3B93E7Cull,  0 },  // UNKNOWN
    { "AERF_Sabutom", 0x17D64C6971BBC55Bull, 14 },  // AERF
    { "AERF_Sabutom", 0xD0B13FE0F3B93E7Cull, 14 },  // AERF
    { "AERF_Temp", 0x15D64C6951BBC55Bull,  0 },  // UNKNOWN
    { "AERF_Temp", 0x1341F5103049EEDBull,  0 },  // UNKNOWN
    { "AERF_Temp", 0x1341F5103049EEDBull, 14 },  // AERF
    { "AERF_Temp", 0x15D64C6951BBC55Bull, 14 },  // AERF
    { "AERF_VDS", 0x12D64C6921BBC55Bull,  0 },  // UNKNOWN
    { "AERF_VDS", 0x12D64C6921BBC55Bull, 14 },  // AERF
    { "Aligofrend", 0x78556C62B2D4F3EEull,  0 },  // UNKNOWN
    { "Allgate_Simple", 0x0000000000000000ull,  1 },  // SIMPLE
    { "Alligator", 0xEEF3D4B2626C5578ull,  1 },  // SIMPLE
    { "Alligator_S-275", 0x54365CB7676284F9ull,  1 },  // SIMPLE
    { "Alutech", 0xC6EF3720AC540F39ull,  2 },  // NORMAL
    { "Aprimatic", 0x4772736565734769ull,  1 },  // SIMPLE
    { "Aprimatic_TR", 0x6947736565737247ull,  0 },  // UNKNOWN
    { "APS", 0x4130850A82610A14ull,  0 },  // UNKNOWN
    { "APS-1100_APS-2550", 0x68732C5056334728ull,  1 },  // SIMPLE
    { "ATA_PTX4", 0x69D885C147ECE6B7ull,  2 },  // NORMAL
    { "ATA_PTX4", 0xB49455FBFBF696A1ull,  2 },  // NORMAL
    { "ATA_PTX4_v2", 0xAA9455FBFBF696A1ull,  2 },  // NORMAL
    { "Audii", 0x2739451414471820ull,  2 },  // NORMAL
    { "Beninca", 0xCEB6AE48B5C63ED2ull,  0 },  // UNKNOWN
    { "Beninca", 0xCEB6AE48B5C63ED2ull,  2 },  // NORMAL
    { "Beninca", 0xCEB6AE48B5C63ED2ull,  4 },  // MAGIC_XOR_1
    { "Beninca_ARC", 0x6EB6AE4815C63ED2ull,  0 },  // UNKNOWN
    { "Beninca_ARC", 0x6EB6AE4815C63ED2ull,  2 },  // NORMAL
    { "Beninca_ARC", 0x6EB6AE4815C63ED2ull,  9 },  // type9
    { "Beninca_ARC", 0x6EB6AE4815C63ED2ull, 11 },  // JAROLIFT
    { "BenincaVA", 0x0D31C8E391691B29ull,  0 },  // UNKNOWN
    { "BenincaVA", 0x0D31C8E391691B29ull, 11 },  // JAROLIFT
    { "BFT", 0x4C6D4D7A55644F76ull,  0 },  // UNKNOWN
    { "BFT", 0x4C6D4D7A55644F76ull,  2 },  // NORMAL
    { "BFT", 0x4C6D4D7A55644F76ull,  3 },  // SECURE
    { "BFT_Miserere", 0x6D69736572657265ull,  2 },  // NORMAL
    { "Cadillac_GM", 0x434144494C4C4143ull,  2 },  // NORMAL
    { "Came_Space", 0x96638C36C99C2C9Bull,  1 },  // SIMPLE
    { "Came_Tam", 0xFEDCBA9876543210ull,  2 },  // NORMAL
    { "Cardin_S449", 0x207DBBE59D386F44ull,  2 },  // NORMAL
    { "Cenmax", 0x1234567890123456ull,  1 },  // SIMPLE
    { "Cenmax_St-5", 0xAABB35BB27590000ull,  0 },  // UNKNOWN
    { "Cenmax_St-5", 0xAAFBFBA8F7CFEDFCull,  1 },  // SIMPLE
    { "Cenmax_St-7", 0x66B446B980AC752Bull,  1 },  // SIMPLE
    { "Cenmax_St-7", 0x6401080764078725ull,  1 },  // SIMPLE
    { "Centurion", 0xEFCDAB8967452301ull,  0 },  // UNKNOWN
    { "Centurion", 0x188B0544A9B1DF14ull,  2 },  // NORMAL
    { "Chrysler", 0x43485259534C4552ull,  2 },  // NORMAL
    { "Clemsa_Mutancode", 0xA1B58921A3A738AAull,  2 },  // NORMAL
    { "Clemsa_Mutancode", 0xE2B414B88AE7BC5Eull,  2 },  // NORMAL
    { "Comunello", 0xF1A3E552C8647E55ull,  2 },  // NORMAL
    { "Daewoo", 0x444145574F4F0000ull,  2 },  // NORMAL
    { "Dea_Mio", 0x08AEDAABAA981903ull,  1 },  // SIMPLE
    { "DoorHan", 0x8455F43584941223ull,  1 },  // SIMPLE
    { "DoorHan_2", 0x8455F43584941233ull,  1 },  // SIMPLE
    { "Doormatic", 0x28D8818108815987ull,  2 },  // NORMAL
    { "Doormatic", 0xE2699723CD8DF1C8ull,  2 },  // NORMAL
    { "DTM_Neo", 0xFC4DE22CD5370320ull,  1 },  // SIMPLE
    { "EcoStar", 0x8607427861394E30ull,  2 },  // NORMAL
    { "Elmes_Poland", 0x9C61FD3A47B8E25Cull,  2 },  // NORMAL
    { "Elvox", 0xBD4D5939A5C2E9B6ull,  2 },  // NORMAL
    { "Elvox", 0x831089DF3F358CF2ull,  2 },  // NORMAL
    { "Erreka", 0x6982697565021997ull,  0 },  // UNKNOWN
    { "Erreka", 0x067D3B7580FFB344ull,  0 },  // UNKNOWN
    { "Erreka", 0x067D3B7580FFB344ull, 12 },  // ERREKA
    { "Erreka", 0x6982697565021997ull, 12 },  // ERREKA
    { "ET_Blue", 0x1961195819891992ull,  2 },  // NORMAL
    { "ET_Blue", 0x9E5E8D8DC6981F47ull,  2 },  // NORMAL
    { "ET_Blue2", 0x3FE6D9CFD11E3303ull,  2 },  // NORMAL
    { "ET_Blue_Mix", 0x1679171218241925ull,  2 },  // NORMAL
    { "ET_Blue_Mix", 0x3DEAA9809846E6B7ull,  2 },  // NORMAL
    { "FAAC_FIX", 0x9B1AF3825CED7364ull,  2 },  // NORMAL
    { "FAAC_RC,XT", 0xFAAC05600001FAACull,  2 },  // NORMAL
    { "FAAC_RC_XT", 0xFAAC05600001FAACull,  2 },  // NORMAL
    { "FAAC_SLH", 0x53696C7669618C14ull,  0 },  // UNKNOWN
    { "FAAC_SLH", 0x53696C7669618C14ull,  2 },  // NORMAL
    { "FAAC_SLH", 0x53696C7669618C14ull,  5 },  // FAAC
    { "Fadini", 0x37C6A58F497402B1ull,  1 },  // SIMPLE
    { "Faraon", 0x8A326438B62287F5ull,  0 },  // UNKNOWN
    { "Faraon", 0x8A326438B62287F5ull,  1 },  // SIMPLE
    { "Faraon", 0x8A326438B62287F5ull,  2 },  // NORMAL
    { "Faraon", 0xF58722B63864328Aull,  2 },  // NORMAL
    { "FFFF_Normal", 0xFFFFFFFFFFFFFFFFull,  2 },  // NORMAL
    { "FFFF_Simple", 0xFFFFFFFFFFFFFFFFull,  1 },  // SIMPLE
    { "Fiat_type", 0x52D6A31154536200ull,  2 },  // NORMAL
    { "Fortress", 0x7A61576437725271ull,  2 },  // NORMAL
    { "Genius", 0x53696C7669611804ull,  0 },  // UNKNOWN
    { "Genius", 0x53696C7669611804ull,  5 },  // FAAC
    { "Genius_Bravo", 0xFAAC05600002FAACull,  2 },  // NORMAL
    { "Gibidi", 0x2626991902991902ull,  1 },  // SIMPLE
    { "GSN", 0xA9748532B7655297ull,  2 },  // NORMAL
    { "Guard_RF-311A", 0x1961DAC2EB198847ull,  2 },  // NORMAL
    { "Harpoon", 0x2587010764070864ull,  1 },  // SIMPLE
    { "Harpoon", 0x2552EF06DCEDED73ull,  1 },  // SIMPLE
    { "HomeGate", 0xA36B4239C30F513Aull,  1 },  // SIMPLE
    { "Honda", 0x484F4E4441200000ull,  2 },  // NORMAL
    { "Hyundai_Asia", 0x4859554E44414920ull,  2 },  // NORMAL
    { "IL-100(Smart)", 0x4030201004030201ull,  1 },  // SIMPLE
    { "IL-100_Smart", 0x4030201004030201ull,  1 },  // SIMPLE
    { "IronLogic", 0x0102030410203040ull,  1 },  // SIMPLE
    { "Jarolift", 0x27193A9B117C0835ull,  0 },  // UNKNOWN
    { "Jarolift", 0x27193A9B117C0835ull,  2 },  // NORMAL
    { "Jarolift", 0x27193A9B117C0835ull, 11 },  // JAROLIFT
    { "Jarolift", 0x27193A9B117C0835ull, 14 },  // AERF
    { "JCM1G_Antonio_Meca", 0x89146E88537903B7ull,  0 },  // UNKNOWN
    { "JCM1G_Antonio_Meca", 0x89146E88537903B7ull, 15 },  // JCM1G
    { "JCM1G_Baleato", 0x89146EC3537903B7ull,  0 },  // UNKNOWN
    { "JCM1G_Baleato", 0x89146EC3537903B7ull, 15 },  // JCM1G
    { "JCM1G_Cas", 0x89146E78537903B7ull,  0 },  // UNKNOWN
    { "JCM1G_Cas", 0x89146E78537903B7ull, 15 },  // JCM1G
    { "JCM1G_Cubells", 0x89146E41537903B7ull,  0 },  // UNKNOWN
    { "JCM1G_Cubells", 0x89146E41537903B7ull, 15 },  // JCM1G
    { "JCM1G_Cyacsa", 0x89146E11537903B7ull,  0 },  // UNKNOWN
    { "JCM1G_Cyacsa", 0x89146E11537903B7ull, 15 },  // JCM1G
    { "JCM1G_DMIL", 0x89146E00537903B7ull,  0 },  // UNKNOWN
    { "JCM1G_DMIL", 0x89146E00537903B7ull, 15 },  // JCM1G
    { "JCM1G_EMFA", 0x89146EF9537903B7ull,  0 },  // UNKNOWN
    { "JCM1G_EMFA", 0x89146EF9537903B7ull, 15 },  // JCM1G
    { "JCM1G_Forsa", 0x89146ED1537903B7ull,  0 },  // UNKNOWN
    { "JCM1G_Forsa", 0x89146ED1537903B7ull, 15 },  // JCM1G
    { "JCM1G_Gandara", 0x89146EA0537903B7ull,  0 },  // UNKNOWN
    { "JCM1G_Gandara", 0x89146EA0537903B7ull, 15 },  // JCM1G
    { "JCM1G_Gibidi", 0x89146E60537903B7ull,  0 },  // UNKNOWN
    { "JCM1G_Gibidi", 0x89146E60537903B7ull, 15 },  // JCM1G
    { "JCM1G_Gibidi2", 0x89146E30537903B7ull,  0 },  // UNKNOWN
    { "JCM1G_Gibidi2", 0x89146E30537903B7ull, 15 },  // JCM1G
    { "JCM1G_Hy_dom", 0x89146E4B537903B7ull,  0 },  // UNKNOWN
    { "JCM1G_Hy_dom", 0x89146E4B537903B7ull, 15 },  // JCM1G
    { "JCM1G_Hybrid", 0x89146E71537903B7ull,  0 },  // UNKNOWN
    { "JCM1G_Hybrid", 0x89146E71537903B7ull, 15 },  // JCM1G
    { "JCM1G_Norton", 0x89146E0A537903B7ull,  0 },  // UNKNOWN
    { "JCM1G_Norton", 0x89146E0A537903B7ull, 15 },  // JCM1G
    { "JCM1G_Nueva_Castilla", 0x89146EA9537903B7ull,  0 },  // UNKNOWN
    { "JCM1G_Nueva_Castilla", 0x89146EA9537903B7ull, 15 },  // JCM1G
    { "JCM1G_Puertas_Lorenzo", 0x89146EB8537903B7ull,  0 },  // UNKNOWN
    { "JCM1G_Puertas_Lorenzo", 0x89146EB8537903B7ull, 15 },  // JCM1G
    { "JCM1G_Pujol", 0x89146E53537903B7ull,  0 },  // UNKNOWN
    { "JCM1G_Pujol", 0x89146E53537903B7ull, 15 },  // JCM1G
    { "JCM1G_Serviparking", 0x89146E21537903B7ull,  0 },  // UNKNOWN
    { "JCM1G_Serviparking", 0x89146E21537903B7ull, 15 },  // JCM1G
    { "JCM1G_Tech", 0x89146E7B537903B7ull,  0 },  // UNKNOWN
    { "JCM1G_Tech", 0x89146E7B537903B7ull, 15 },  // JCM1G
    { "JCM1G_Zibor", 0x89146E03537903B7ull,  0 },  // UNKNOWN
    { "JCM1G_Zibor", 0x89146E03537903B7ull, 15 },  // JCM1G
    { "JCM_Gen2", 0x012083E677191973ull,  0 },  // UNKNOWN
    { "JCM_Gen2", 0x012083E677191973ull, 16 },  // JCM_GEN2
    { "JCM_Tech", 0x89146E59537903B7ull,  1 },  // SIMPLE
    { "Jolly_Motors", 0xBBEE9EDDAAF97ECCull,  1 },  // SIMPLE
    { "KAT_8455F435", 0x8455F43584941223ull,  2 },  // NORMAL
    { "KEY", 0x30317B307D794471ull,  1 },  // SIMPLE
    { "KEY_Vintage", 0x30317B307D794471ull,  1 },  // SIMPLE
    { "KGB/Subaru", 0x0000000023304758ull,  2 },  // NORMAL
    { "KGB/Subaru", 0x0000000023304758ull,  5 },  // FAAC
    { "KGB/Subaru", 0x0000000023304758ull,  6 },  // MAGIC_SERIAL_1
    { "KGB_Subaru", 0x0000000023304758ull,  0 },  // UNKNOWN
    { "KGB_Subaru_alt", 0x2330475800000000ull,  6 },  // MAGIC_SERIAL_1
    { "KH6_a", 0x0001020304050607ull,  0 },  // UNKNOWN
    { "KH6_a", 0x0001020304050607ull,  2 },  // NORMAL
    { "KH6_a", 0x0001020304050607ull, 12 },  // ERREKA
    { "KH6_b", 0x08090A0B0C0D0E0Full,  0 },  // UNKNOWN
    { "KH6_b", 0x08090A0B0C0D0E0Full,  2 },  // NORMAL
    { "KH6_b", 0x08090A0B0C0D0E0Full, 12 },  // ERREKA
    { "KIA", 0xA8F5DFFC8DAA5CDBull, 10 },  // KINGGATES
    { "KIA_Hyundai_V3&4", 0xA8F5DFFC8DAA5CDBull,  2 },  // NORMAL
    { "KIA_Hyundai_V3&4", 0xA8F5DFFC8DAA5CDBull, 10 },  // KINGGATES
    { "KIA_Hyundai_V3&4", 0xCB72B95709057920ull, 10 },  // KINGGATES
    { "KIA_Hyundai_V3_4_New", 0xCB72B95709057920ull,  0 },  // UNKNOWN
    { "KIA_Hyundai_V3_4_Old", 0xA8F5DFFC8DAA5CDBull,  0 },  // UNKNOWN
    { "KIA_Hyundai_V5", 0x535446524B453030ull,  2 },  // NORMAL
    { "KIA_Hyundai_V5", 0x30D320F9CFEA15CBull,  9 },  // type9
    { "KIA_Hyundai_V5", 0x535446524B453030ull,  9 },  // type9
    { "KIA_Hyundai_V5_New", 0x30D320F9CFEA15CBull,  0 },  // UNKNOWN
    { "KIA_Hyundai_V5_Old", 0x535446524B453030ull,  0 },  // UNKNOWN
    { "KIAV5", 0x535446524B453030ull,  0 },  // UNKNOWN
    { "KIAV5", 0x535446524B453030ull, 13 },  // PUJOL
    { "KIAV6A", 0x638664A880AA23FCull,  0 },  // UNKNOWN
    { "KIAV6A", 0x638664A880AA23FCull, 11 },  // JAROLIFT
    { "KIAV6B", 0x6B8E6CA088A22BF4ull,  0 },  // UNKNOWN
    { "KIAV6B", 0x6B8E6CA088A22BF4ull, 12 },  // ERREKA
    { "Kingates_Stylo4k", 0x414C455831393830ull,  1 },  // SIMPLE
    { "Kingates_Stylo4k", 0x414C455831393830ull,  2 },  // NORMAL
    { "Kingates_Stylo4k", 0x414C455831393830ull, 10 },  // KINGGATES
    { "Kingates_Stylo4k", 0x414C455831393830ull, 13 },  // PUJOL
    { "Lacosta", 0x656E79644E47414Dull,  0 },  // UNKNOWN
    { "Leopard", 0x1067DC33E7D88A46ull,  0 },  // UNKNOWN
    { "Leopard", 0x1067DC33E7D88A46ull,  1 },  // SIMPLE
    { "Leopard", 0x1067DC33E7D88A46ull,  2 },  // NORMAL
    { "Leopard", 0x468AD8E733DC6710ull,  2 },  // NORMAL
    { "Leopard_alt", 0x08AEABA998190301ull,  1 },  // SIMPLE
    { "Magic_1", 0x0000000023304758ull,  6 },  // MAGIC_SERIAL_1
    { "Magic_1", 0x0000000023304758ull,  7 },  // MAGIC_SERIAL_2
    { "Magic_2", 0x0000000033205748ull,  0 },  // UNKNOWN
    { "Magic_2", 0x0000000033205748ull,  2 },  // NORMAL
    { "Magic_2", 0x0000000033205748ull,  6 },  // MAGIC_SERIAL_1
    { "Magic_2", 0x0000000033205748ull,  7 },  // MAGIC_SERIAL_2
    { "Magic_2_alt", 0x3320485700000000ull,  7 },  // MAGIC_SERIAL_2
    { "Magic_3", 0xAC35BB2759000000ull,  0 },  // UNKNOWN
    { "Magic_3", 0xAC35BB2759000000ull,  2 },  // NORMAL
    { "Magic_3", 0xAC35BB2759000000ull,  7 },  // MAGIC_SERIAL_2
    { "Magic_3", 0xAC35BB2759000000ull,  8 },  // MAGIC_SERIAL_3
    { "Magic_4", 0x9804655AA5000000ull,  0 },  // UNKNOWN
    { "Magic_4", 0x9804655AA5000000ull,  2 },  // NORMAL
    { "Magic_4", 0x9804655AA5000000ull,  7 },  // MAGIC_SERIAL_2
    { "Magic_4", 0x9804655AA5000000ull,  8 },  // MAGIC_SERIAL_3
    { "Mc_Garcia", 0x6CF2248AD50B75EFull,  1 },  // SIMPLE
    { "Merlin", 0x3E461AB4F76DA19Bull,  2 },  // NORMAL
    { "Miserere", 0x6D69736572657265ull,  2 },  // NORMAL
    { "Mitsubishi", 0x4D49545355424953ull,  2 },  // NORMAL
    { "Monarch", 0x4292903083134583ull,  2 },  // NORMAL
    { "Mongoose", 0xD5A5E7B2A7C1A0BAull,  2 },  // NORMAL
    { "Mongoose", 0xBAA0C1A7B2E7A5D5ull,  2 },  // NORMAL
    { "Mongoose_Cenmax", 0x5634129078563412ull,  2 },  // NORMAL
    { "Motorline", 0x572768229476CAFFull,  2 },  // NORMAL
    { "Mutanco_Mutancode", 0xAA38A7A32189B5A1ull,  0 },  // UNKNOWN
    { "Mutanco_Mutancode", 0xAA38A7A32189B5A1ull,  2 },  // NORMAL
    { "NICE_Flor_S", 0x1234567812345678ull,  2 },  // NORMAL
    { "NICE_Flor_S", 0x1243567812345678ull,  2 },  // NORMAL
    { "NICE_MHOUSE", 0x484D6C6D73545253ull,  1 },  // SIMPLE
    { "NICE_Smilo", 0x54524D534543494Eull,  1 },  // SIMPLE
    { "Nissan", 0x4E495353414E2000ull,  2 },  // NORMAL
    { "Normal_Learn", 0x0102030405060708ull,  2 },  // NORMAL
    { "Normstahl", 0x9DA08153CF312BA7ull,  1 },  // SIMPLE
    { "Novoferm", 0x314C3865304E3961ull,  1 },  // SIMPLE
    { "Obama", 0x140A61820A853041ull,  0 },  // UNKNOWN
    { "Obama2", 0xF9846267B75C3654ull,  0 },  // UNKNOWN
    { "Old_KIA_Hyu", 0x0000000000000000ull,  0 },  // UNKNOWN
    { "Pandora_DEA", 0x2156EB02D8E9B977ull,  1 },  // SIMPLE
    { "Pandora_GIBIDI", 0x2255EA01DBEABA76ull,  1 },  // SIMPLE
    { "Pandora_M101", 0x381D7D9A2A17AE99ull,  1 },  // SIMPLE
    { "Pandora_M101_v2", 0x3E461AF7F76DA19Bull,  2 },  // NORMAL
    { "Pandora_MCODE", 0x2354E900DAEBBB75ull,  1 },  // SIMPLE
    { "Pandora_NISSAN", 0x2750ED04DEEFBF71ull,  2 },  // NORMAL
    { "Pandora_PRO", 0x1B36977B281597ACull,  1 },  // SIMPLE
    { "Pandora_PRO2", 0x7EAF1E9A392B19B9ull,  1 },  // SIMPLE
    { "Pandora_PRO2_v2", 0x7BCBEEB4376EDCBFull,  2 },  // NORMAL
    { "Pandora_SUBARU", 0x3519B934A4227995ull,  1 },  // SIMPLE
    { "Pandora_SUZUKI", 0x2552EF06DCEDBD73ull,  1 },  // SIMPLE
    { "Pandora_Test_Debug_2", 0x0132456789ABCDEFull,  1 },  // SIMPLE
    { "Pandora_Unknown_1", 0x2453EE07DDECBC72ull,  1 },  // SIMPLE
    { "Pandora_Unknown_2", 0x2651EC05DFEEBE70ull,  1 },  // SIMPLE
    { "Pandora_Unknown_2_v2", 0x2626269919029919ull,  0 },  // UNKNOWN
    { "Pantera", 0x4D41474E64796E65ull,  1 },  // SIMPLE
    { "Pantera_CLK", 0x4130850A82610A14ull,  1 },  // SIMPLE
    { "Pantera_XS/Jaguar", 0x67732C5056334627ull,  1 },  // SIMPLE
    { "Pantera_XS_Jaguar", 0x67732C5056334627ull,  1 },  // SIMPLE
    { "Partisan_RX", 0xAD3C12A17028F11Eull,  1 },  // SIMPLE
    { "Pecinin", 0x352BABACA5F4DFE0ull,  1 },  // SIMPLE
    { "Phantom_Hiland", 0x0086139571067575ull,  2 },  // NORMAL
    { "Pujol", 0xFFCC583618522154ull,  0 },  // UNKNOWN
    { "Pujol", 0xFFCC583618522154ull, 13 },  // PUJOL
    { "Pujol_Vario", 0x89146E1A537903B7ull,  1 },  // SIMPLE
    { "Q", 0x00E0000000000000ull,  0 },  // UNKNOWN
    { "Reef", 0x478819EBC2DA6119ull,  2 },  // NORMAL
    { "Reff", 0x6912FA557DC2418Aull,  0 },  // UNKNOWN
    { "Reff", 0x6912FA557DC2418Aull,  1 },  // SIMPLE
    { "Reff", 0x6912FA557DC2418Aull,  2 },  // NORMAL
    { "Rifcho", 0x8A41C27D55FA1269ull,  2 },  // NORMAL
    { "Rosh", 0x05AEDAABAA981903ull,  1 },  // SIMPLE
    { "Rossi", 0xFADA12FADA34F0DAull,  1 },  // SIMPLE
    { "SEA", 0x1010101010101010ull,  1 },  // SIMPLE
    { "Seav", 0x472369229077CAFEull,  2 },  // NORMAL
    { "Seav", 0x54647F1ED18AB1DCull,  2 },  // NORMAL
    { "Sherif", 0x789418A994253312ull,  0 },  // UNKNOWN
    { "Sheriff", 0x12332594A9189478ull,  1 },  // SIMPLE
    { "Simple_XOR", 0x0102030405060708ull,  1 },  // SIMPLE
    { "SL_A2-A4", 0x9BF7F89BF8FE78DAull,  1 },  // SIMPLE
    { "SL_A6-A9/Tomahawk_9010", 0x5504045708301203ull,  1 },  // SIMPLE
    { "SL_A6-A9_Tomahawk_9010", 0x5504045708301203ull,  1 },  // SIMPLE
    { "SL_B6,B9_dop", 0xF6E5D4B32ABADCFEull,  1 },  // SIMPLE
    { "SL_B6_B9_dop", 0xF6E5D4B32ABADCFEull,  1 },  // SIMPLE
    { "Sommer", 0x7BCBEED4376EDCBFull,  2 },  // NORMAL
    { "Sommer(fsk476)", 0x7BCBEED4376EDCBFull,  2 },  // NORMAL
    { "Sommer_FM_868", 0x8765432187654321ull,  2 },  // NORMAL
    { "Sommer_fsk476", 0x7BCBEED4376EDCBFull,  2 },  // NORMAL
    { "Stagnoli", 0xE66BEA84516CE32Dull,  0 },  // UNKNOWN
    { "Stagnoli", 0xE66BEA84516CE32Dull, 17 },  // STAGNOLI
    { "StarA8A9", 0x5504045708301203ull,  2 },  // NORMAL
    { "Starline12", 0x1299334B2639CE6Cull,  0 },  // UNKNOWN
    { "Starline25", 0x2687010764070864ull,  0 },  // UNKNOWN
    { "Starline74", 0x74914BFC701C6622ull,  0 },  // UNKNOWN
    { "Starline89", 0x89336337B72386F4ull,  0 },  // UNKNOWN
    { "StarLine_A2", 0x9BF7F89BF8FE78DAull,  1 },  // SIMPLE
    { "StarLine_B6", 0xF6E5D4B32ABADCFEull,  1 },  // SIMPLE
    { "StarlineA2", 0xDA78FEF89BF8F79Bull,  0 },  // UNKNOWN
    { "StarlineA8", 0x0312300857040455ull,  0 },  // UNKNOWN
    { "StarlineB6", 0xFEDCBA2AB3D4E5F6ull,  0 },  // UNKNOWN
    { "Steelmate", 0xB3E5625A8CCD7139ull,  2 },  // NORMAL
    { "Stilmatic", 0x0123456789ABCDEFull,  2 },  // NORMAL
    { "Superrollo", 0xAA8376E5F9174608ull,  2 },  // NORMAL
    { "Suzuki", 0x53555A554B490000ull,  2 },  // NORMAL
    { "Teco", 0xB51526E8F126D1D7ull,  0 },  // UNKNOWN
    { "Teco", 0xB51526E8F126D1D7ull,  1 },  // SIMPLE
    { "Teco", 0xB51526E8F126D1D7ull,  2 },  // NORMAL
    { "Telcoma", 0xAAEFADC47683768Cull,  0 },  // UNKNOWN
    { "Telcoma", 0xAAEFADC47683768Cull, 18 },  // TELCOMA_HI
    { "Telcoma_tbl_lo", 0xCD23CA482367583Cull,  0 },  // UNKNOWN
    { "Telcoma_tbl_lo", 0xCD23CA482367583Cull, 19 },  // TELCOMA_LO
    { "TEST", 0xAA88AAEBAADAAA19ull,  2 },  // NORMAL
    { "Test1", 0xAABBCCDDEEFFAABBull,  1 },  // SIMPLE
    { "Tomahawk_TZ-9030", 0x6408076407018725ull,  1 },  // SIMPLE
    { "Tomahawk_Z,X_3-5", 0x6F5E4D3B2AABCDEFull,  1 },  // SIMPLE
    { "Tomahawk_Z_X_3-5", 0x6F5E4D3B2AABCDEFull,  1 },  // SIMPLE
    { "Tomohawk", 0x5504045708301203ull,  0 },  // UNKNOWN
    { "Tomohawk68", 0x6813FB547CC34289ull,  0 },  // UNKNOWN
    { "Tomohawk9010", 0x6408076407018725ull,  0 },  // UNKNOWN
    { "Tomohawk9020", 0xEFCDAB2A3B4D5E6Full,  0 },  // UNKNOWN
    { "Toyota", 0x544F594F54410000ull,  2 },  // NORMAL
    { "Toyotexusa_l", 0x00AAE199948A8BB1ull,  0 },  // UNKNOWN
    { "Unknown_11", 0x0C606F0C6F69EF4Dull,  1 },  // SIMPLE
    { "Unknown_12", 0x468AD8E732DB6411ull,  1 },  // SIMPLE
    { "Unknown_13", 0x3471042231910422ull,  1 },  // SIMPLE
    { "Unknown_21", 0x97C2294BBA403729ull,  1 },  // SIMPLE
    { "Unknown_22_Simple", 0x715272376457617Aull,  1 },  // SIMPLE
    { "Unknown_26_Simple", 0x1166DB32E8D98947ull,  1 },  // SIMPLE
    { "Unknown_27_Simple", 0x945B8F9EC345380Cull,  1 },  // SIMPLE
    { "Unknown_28", 0x1972100719800719ull,  1 },  // SIMPLE
    { "Unknown_30", 0x77633C4046235637ull,  1 },  // SIMPLE
    { "Unknown_31", 0x1C707F1C7F79FE5Dull,  1 },  // SIMPLE
    { "Unknown_32", 0xE6F5C4A33AAACCEEull,  1 },  // SIMPLE
    { "Unknown_33", 0xE6F4C4A33AAACCEEull,  1 },  // SIMPLE
    { "Unknown_34", 0x02233584B9088468ull,  1 },  // SIMPLE
    { "Unknown_35", 0x87D2395BAA502739ull,  1 },  // SIMPLE
    { "Unknown_36", 0x539899F05EA841DBull,  1 },  // SIMPLE
    { "Unknown_37", 0xB7ABBABBBEB8BAB2ull,  1 },  // SIMPLE
    { "Unknown_38", 0xC1F94051960AAADFull,  1 },  // SIMPLE
    { "Unknown_39", 0xB4DCF40FCD460114ull,  1 },  // SIMPLE
    { "Unknown_40", 0x42A8507BA53F26FAull,  1 },  // SIMPLE
    { "Unknown_41", 0x635683FC9B6A67C5ull,  1 },  // SIMPLE
    { "Unknown_42", 0x7C5D973077E1CA60ull,  1 },  // SIMPLE
    { "Unknown_43", 0x3C1F4DAA969BB87Aull,  1 },  // SIMPLE
    { "Unknown_44", 0xEBDC8DC8EAF39FD6ull,  1 },  // SIMPLE
    { "Unknown_47", 0x94FABA8EB67684FCull,  1 },  // SIMPLE
    { "Unknown_53", 0x2750ED04DEEFBF71ull,  1 },  // SIMPLE
    { "Unknown_54", 0xAD3C12A17028F101ull,  1 },  // SIMPLE
    { "Unknown_55", 0x70732C505633492Aull,  1 },  // SIMPLE
    { "Unknown_56", 0xFA0EBCF967CB1257ull,  1 },  // SIMPLE
    { "Unknown_57", 0x2219017622190177ull,  1 },  // SIMPLE
    { "Unknown_58", 0x8070047111797064ull,  1 },  // SIMPLE
    { "Unknown_59", 0x1998100119730319ull,  2 },  // NORMAL
    { "Unknown_60", 0x0130682882644842ull,  2 },  // NORMAL
    { "Unknown_66", 0x55AA649B087757B2ull,  1 },  // SIMPLE
    { "Unknown_68", 0xF5E5D4B32ABADCFEull,  1 },  // SIMPLE
    { "Unknown_7", 0x89336337B72386F4ull,  1 },  // SIMPLE
    { "Unknown_70", 0xF9E5D4B32ABADCFEull,  1 },  // SIMPLE
    { "Unknown_71", 0x74914BFC701C6622ull,  1 },  // SIMPLE
    { "Unknown_72", 0x9CD061A1D0F5AC3Eull,  2 },  // NORMAL
    { "Unknown_8", 0x6813FB547CC34289ull,  1 },  // SIMPLE
    { "Unknown_9", 0x1299334B2639CE6Cull,  1 },  // SIMPLE
    { "Vag", 0x8BC9E46704700800ull,  1 },  // SIMPLE
    { "VAG_Custom_Seed", 0x00000000C3644917ull,  2 },  // NORMAL
    { "VAG_HELLA_PWM", 0xE5D2C83529C113E6ull,  2 },  // NORMAL
    { "VAG_HELLA_VPM", 0x685B9D8C5A130221ull,  2 },  // NORMAL
    { "VAG_HELLA_VPM2", 0x32130221685B9D8Cull,  2 },  // NORMAL
    { "VAG_Key_1", 0x01376C86ADABCC43ull,  2 },  // NORMAL
    { "VAG_Key_2", 0x074DE859C12F36ABull,  2 },  // NORMAL
    { "VAG_Key_3", 0x02377C65CEDC42EAull,  2 },  // NORMAL
    { "VAG_Key_4", 0xA453E861D9B720FCull,  2 },  // NORMAL
    { "VAG_Key_5", 0x038AA37B1E561F83ull,  2 },  // NORMAL
    { "VAG_Key_6", 0x84B619C52E0A3FD7ull,  2 },  // NORMAL
    { "Vauweh", 0xF250006EF29E030Eull,  2 },  // NORMAL
    { "Verex", 0x554D495F49543942ull,  2 },  // NORMAL
    { "Wisniowski", 0xCDAB896745ABCDADull,  2 },  // NORMAL
    { "Wisniowski", 0x17A6D5B9B92786A5ull,  2 },  // NORMAL
    { "Wisniowski1Rv", 0xADCDAB456789ABCDull,  2 },  // NORMAL
    { "Wisniowski2", 0x3B0B8D6C7EA12B80ull,  2 },  // NORMAL
    { "Zero_Normal", 0x0000000000000000ull,  2 },  // NORMAL
    { "Zero_Simple", 0x0000000000000000ull,  1 },  // SIMPLE
    { "ZX-730-750-1055", 0xB51A7AAB27351596ull,  0 },  // UNKNOWN
    { "ZX-730-750-1055", 0xB51A7AAB27351596ull,  1 },  // SIMPLE
    { "ZX-730-750-1055", 0xB51A7AAB27351596ull,  2 },  // NORMAL
    { "ZX-730-750-1055_alt", 0xBBEEDDAAF97ECCCCull,  1 },  // SIMPLE
};
static const unsigned PP_EMBEDDED_KEELOQ_KEY_COUNT =
    sizeof(PP_EMBEDDED_KEELOQ_KEYS) / sizeof(PP_EMBEDDED_KEELOQ_KEYS[0]);
