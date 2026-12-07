"""
CATIA V5 (.stl) -> Blender 3B Hurda Düşüş ve Sıkışma Simülasyonu
-----------------------------------------------------------------
Kullanım:
1. CATIA V5'ten Kalıp/Hurda Tavasını (sabit) ve Hurda Parçasını (hareketli)
   aynı montaj koordinat sisteminde ayrı ayrı .stl olarak dışa aktarın.
2. Aşağıdaki KULLANICI AYARLARI bölümündeki dosya yollarını güncelleyin.
3. Blender'ı açın -> Scripting sekmesi -> Open -> bu dosyayı seçin -> Run Script
"""

import os
import struct
import bpy
from mathutils import Vector, Matrix

# ==============================================================================
# 1. KULLANICI AYARLARI (BURAYI KENDİ DOSYALARINIZA GÖRE DÜZENLEYİN)
# ==============================================================================
KALIP_STL = r"C:\hurda_analiz\kalip_tava.stl"   # Sabit kalıp + hurda tavası STL yolu
HURDA_STL = r"C:\hurda_analiz\hurda.stl"        # Düşecek hurda parçası STL yolu
CIKTI_KLASORU = r"C:\hurda_analiz\cikti"        # Render ve MP4 çıktı klasörü

STL_BIRIMI_MM = True             # CATIA V5 varsayılanı mm'dir (True bırakın)
SURTUNME_KATSAYISI = 0.20        # Statik/dinamik sürtünme katsayısı (μs)
HURDA_KUTLE_KG = 0.35            # Hurda parçasının kütlesi (kg)
TAVA_EGIMI_DERECE = 20.0         # Bilgi kartında gösterilecek tava eğim açısı

SIMULASYON_SURESI_SN = 3.5       # Fizik simülasyonu süresi (saniye)
FPS = 30                         # Saniyedeki kare sayısı
YAVAS_CEKIM_CARPANI = 0.25       # 0.25x yavaş çekim görünümü için
SIKISMA_HIZ_ESIGI_MS = 0.06      # Bu hızın (m/s) altına düşüp kalırsa sıkışma sayılır
SIKISMA_SURE_ESIGI_KARE = 15     # Ardışık kaç kare eşik altında kalırsa takıldı sayılır

TEST_MODU_HIZLI_RENDER = False   # True yaparsanız düşük çözünürlükte hızlı önizleme alır

# ==============================================================================
# 2. YARDIMCI FONKSİYONLAR (CONTEXT HATASINA KARŞI BAĞIMSIZ)
# ==============================================================================
def sahneyi_temizle():
    """Pencere ve Scripting arayüzünü bozmadan sahnedeki tüm objeleri temizler."""
    scene = bpy.context.scene
    if scene.rigidbody_world:
        try:
            with bpy.context.temp_override(scene=scene):
                bpy.ops.rigidbody.world_remove()
        except Exception:
            pass

    for obj in list(bpy.data.objects):
        bpy.data.objects.remove(obj, do_unlink=True)
    for mesh in list(bpy.data.meshes):
        bpy.data.meshes.remove(mesh)
    for mat in list(bpy.data.materials):
        bpy.data.materials.remove(mat)
    for cam in list(bpy.data.cameras):
        bpy.data.cameras.remove(cam)
    for light in list(bpy.data.lights):
        bpy.data.lights.remove(light)
    for curve in list(bpy.data.curves):
        bpy.data.curves.remove(curve)


def _stl_oku_saf_python(dosya_yolu):
    """Hem Binary hem ASCII STL dosyalarını context gerektirmeden okur."""
    with open(dosya_yolu, "rb") as f:
        veri = f.read()

    if len(veri) < 84:
        raise ValueError(f"Geçersiz STL dosyası: {dosya_yolu}")

    # Binary mi ASCII mi kontrol et
    ucgen_sayisi = struct.unpack("<I", veri[80:84])[0]
    beklenen_boyut = 84 + ucgen_sayisi * 50

    noktalar = []
    yuzeyler = []

    if len(veri) == beklenen_boyut and ucgen_sayisi > 0:
        # Binary STL
        offset = 84
        for i in range(ucgen_sayisi):
            # 12 float (normal + 3 vertex), ardından 2 byte attribute
            vals = struct.unpack_from("<12fH", veri, offset)
            v1 = (vals[3], vals[4], vals[5])
            v2 = (vals[6], vals[7], vals[8])
            v3 = (vals[9], vals[10], vals[11])
            idx = len(noktalar)
            noktalar.extend((v1, v2, v3))
            yuzeyler.append((idx, idx + 1, idx + 2))
            offset += 50
    else:
        # ASCII STL
        metin = veri.decode("utf-8", errors="ignore").splitlines()
        gecici = []
        for satir in metin:
            s = satir.strip()
            if s.startswith("vertex "):
                parcalar = s.split()
                if len(parcalar) >= 4:
                    gecici.append((float(parcalar[1]), float(parcalar[2]), float(parcalar[3])))
                    if len(gecici) == 3:
                        idx = len(noktalar)
                        noktalar.extend(gecici)
                        yuzeyler.append((idx, idx + 1, idx + 2))
                        gecici = []

    return noktalar, yuzeyler


def stl_ice_aktar(dosya_yolu, isim):
    if not os.path.exists(dosya_yolu):
        raise FileNotFoundError(f"STL dosyası bulunamadı: {dosya_yolu}")

    noktalar, yuzeyler = _stl_oku_saf_python(dosya_yolu)
    if not noktalar or not yuzeyler:
        raise ValueError(f"STL dosyasından geometri okunamadı: {dosya_yolu}")

    mesh = bpy.data.meshes.new(name=f"{isim}_Mesh")
    mesh.from_pydata(noktalar, [], yuzeyler)
    mesh.update()

    # CATIA mm -> Blender metre dönüşümü (doğrudan mesh verisine uygula)
    if STL_BIRIMI_MM:
        mesh.transform(Matrix.Scale(0.001, 4))
        mesh.update()

    obje = bpy.data.objects.new(isim, mesh)
    bpy.context.scene.collection.objects.link(obje)
    return obje


def orijini_merkeze_al(obje):
    """Obje orijinini context kullanmadan geometrinin ağırlık merkezine taşır."""
    mesh = obje.data
    if not mesh.vertices:
        return
    merkez = sum((v.co for v in mesh.vertices), Vector((0.0, 0.0, 0.0))) / len(mesh.vertices)
    mesh.transform(Matrix.Translation(-merkez))
    mesh.update()
    obje.location = obje.location + merkez


def malzeme_ata(obje, isim, renk_rgba, metallic=0.3, roughness=0.45):
    mat = bpy.data.materials.new(name=isim)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    if bsdf:
        bsdf.inputs["Base Color"].default_value = renk_rgba
        bsdf.inputs["Metallic"].default_value = metallic
        bsdf.inputs["Roughness"].default_value = roughness
    obje.data.materials.append(mat)


def sinir_kutusu_merkezi_ve_boyutu(obje):
    bpy.context.view_layer.update()
    koseler = [obje.matrix_world @ Vector(c) for c in obje.bound_box]
    min_v = Vector((min(v.x for v in koseler), min(v.y for v in koseler), min(v.z for v in koseler)))
    max_v = Vector((max(v.x for v in koseler), max(v.y for v in koseler), max(v.z for v in koseler)))
    merkez = (min_v + max_v) * 0.5
    boyut = max_v - min_v
    return merkez, boyut


def bakis_yonune_hizala(kamera_obje, hedef_nokta):
    yon = hedef_nokta - kamera_obje.location
    rot_quat = yon.to_track_quat("-Z", "Y")
    kamera_obje.rotation_euler = rot_quat.to_euler()


# ==============================================================================
# 3. FİZİK KURULUMU VE SİMÜLASYON
# ==============================================================================
def main():
    os.makedirs(CIKTI_KLASORU, exist_ok=True)
    orto_klasor = os.path.join(CIKTI_KLASORU, "orto")
    izo_klasor = os.path.join(CIKTI_KLASORU, "izo")
    os.makedirs(orto_klasor, exist_ok=True)
    os.makedirs(izo_klasor, exist_ok=True)

    sahneyi_temizle()
    scene = bpy.context.scene
    scene.render.fps = FPS
    toplam_kare = int(SIMULASYON_SURESI_SN * FPS)
    scene.frame_start = 1
    scene.frame_end = toplam_kare

    # Yerçekimi
    scene.use_gravity = True
    scene.gravity = (0.0, 0.0, -9.81)

    # İçe aktarım (context hatası olmadan)
    kalip = stl_ice_aktar(KALIP_STL, "Kalip_Tava")
    hurda = stl_ice_aktar(HURDA_STL, "Hurda")
    orijini_merkeze_al(hurda)

    # Malzemeler
    malzeme_ata(kalip, "Tava_Mat", (0.55, 0.40, 0.22, 1.0), metallic=0.45, roughness=0.40)
    malzeme_ata(hurda, "Hurda_Mat", (0.92, 0.28, 0.06, 1.0), metallic=0.35, roughness=0.35)

    # Rigid Body World
    if not scene.rigidbody_world:
        with bpy.context.temp_override(scene=scene):
            bpy.ops.rigidbody.world_add()
    rbw = scene.rigidbody_world
    rbw.substeps_per_frame = 60
    rbw.solver_iterations = 30
    rbw.time_scale = 1.0
    rbw.point_cache.frame_start = 1
    rbw.point_cache.frame_end = toplam_kare

    # Kalıp / Tava -> Sabit (PASSIVE) MESH çarpışması
    with bpy.context.temp_override(scene=scene, active_object=kalip, selected_objects=[kalip]):
        bpy.ops.rigidbody.object_add()
    kalip.rigid_body.type = "PASSIVE"
    kalip.rigid_body.collision_shape = "MESH"
    kalip.rigid_body.mesh_source = "FINAL"
    kalip.rigid_body.friction = SURTUNME_KATSAYISI
    kalip.rigid_body.restitution = 0.08
    kalip.rigid_body.use_margin = True
    kalip.rigid_body.collision_margin = 0.0005

    # Hurda -> Hareketli (ACTIVE) MESH çarpışması
    with bpy.context.temp_override(scene=scene, active_object=hurda, selected_objects=[hurda]):
        bpy.ops.rigidbody.object_add()
    hurda.rigid_body.type = "ACTIVE"
    hurda.rigid_body.mass = HURDA_KUTLE_KG
    hurda.rigid_body.collision_shape = "MESH"
    hurda.rigid_body.mesh_source = "FINAL"
    hurda.rigid_body.friction = SURTUNME_KATSAYISI
    hurda.rigid_body.restitution = 0.12
    hurda.rigid_body.use_margin = True
    hurda.rigid_body.collision_margin = 0.0005
    hurda.rigid_body.linear_damping = 0.02
    hurda.rigid_body.angular_damping = 0.05

    # Fiziği hesapla (Bake)
    print("3B çarpışma simülasyonu hesaplanıyor...")
    with bpy.context.temp_override(scene=scene):
        bpy.ops.ptcache.bake_all(bake=True)

    # Kare kare konum ve hız analizi
    konumlar = []
    hizlar = []
    sikisma_karesi = None
    esik_sayac = 0

    for f in range(1, toplam_kare + 1):
        scene.frame_set(f)
        pos = hurda.matrix_world.translation.copy()
        konumlar.append(pos)
        if len(konumlar) >= 2:
            v = (konumlar[-1] - konumlar[-2]).length * FPS
        else:
            v = 0.0
        hizlar.append(v)

        if f > 10 and v < SIKISMA_HIZ_ESIGI_MS:
            esik_sayac += 1
            if esik_sayac >= SIKISMA_SURE_ESIGI_KARE and sikisma_karesi is None:
                sikisma_karesi = f
        else:
            esik_sayac = 0

    son_hiz = hizlar[sikisma_karesi - 1] if sikisma_karesi else hizlar[-1]
    print(f"Simülasyon tamamlandı. Sıkışma karesi: {sikisma_karesi}, Referans hız: {son_hiz:.3f} m/s")

    # 3D Yörünge İzi (Turkuaz çizgi)
    curve_data = bpy.data.curves.new("YorungeCurve", type="CURVE")
    curve_data.dimensions = "3D"
    curve_data.bevel_depth = 0.0025
    spline = curve_data.splines.new("POLY")
    spline.points.add(len(konumlar) - 1)
    for i, p in enumerate(konumlar):
        spline.points[i].co = (p.x, p.y, p.z, 1.0)
    yorunge_obj = bpy.data.objects.new("Hurda_Yorunge", curve_data)
    scene.collection.objects.link(yorunge_obj)
    malzeme_ata(yorunge_obj, "Yorunge_Mat", (0.10, 0.85, 0.95, 1.0), metallic=0.0, roughness=0.2)

    # Işıklandırma ve Arka Plan
    world = bpy.data.worlds.new("AnalizWorld")
    scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    if bg:
        bg.inputs[0].default_value = (0.09, 0.12, 0.18, 1.0)
        bg.inputs[1].default_value = 1.0

    sun_data = bpy.data.lights.new(name="SunLight", type="SUN")
    sun_data.energy = 3.0
    sun_obj = bpy.data.objects.new("SunLight", sun_data)
    sun_obj.location = (2, -2, 4)
    scene.collection.objects.link(sun_obj)

    area_data = bpy.data.lights.new(name="AreaLight", type="AREA")
    area_data.energy = 150.0
    area_data.size = 2.0
    area_obj = bpy.data.objects.new("AreaLight", area_data)
    area_obj.location = (-1.5, 1.5, 2.5)
    scene.collection.objects.link(area_obj)

    # Kadraj hesabı
    hurda_merkez, hurda_boyut = sinir_kutusu_merkezi_ve_boyutu(hurda)
    kalip_merkez, kalip_boyut = sinir_kutusu_merkezi_ve_boyutu(kalip)
    odak = (hurda_merkez * 0.6) + (kalip_merkez * 0.4)
    olcek_mesafe = max(hurda_boyut.length * 4.5, kalip_boyut.length * 0.75, 0.6)

    # Kamera 1: Ortogonal
    cam_orto_data = bpy.data.cameras.new("Cam_Orto")
    cam_orto_data.type = "ORTHO"
    cam_orto_data.ortho_scale = olcek_mesafe * 0.85
    cam_orto = bpy.data.objects.new("Cam_Orto", cam_orto_data)
    cam_orto.location = (odak.x, odak.y, odak.z + olcek_mesafe)
    scene.collection.objects.link(cam_orto)
    bakis_yonune_hizala(cam_orto, odak)

    # Kamera 2: İzometrik
    cam_izo_data = bpy.data.cameras.new("Cam_Izo")
    cam_izo_data.type = "PERSP"
    cam_izo_data.lens = 45
    cam_izo = bpy.data.objects.new("Cam_Izo", cam_izo_data)
    cam_izo.location = (odak.x + olcek_mesafe * 0.75, odak.y - olcek_mesafe * 0.75, odak.z + olcek_mesafe * 0.65)
    scene.collection.objects.link(cam_izo)
    bakis_yonune_hizala(cam_izo, odak)

    # Render motoru
    mevcut_motorlar = [e.identifier for e in scene.render.bl_rna.properties["engine"].enum_items]
    scene.render.engine = "BLENDER_EEVEE_NEXT" if "BLENDER_EEVEE_NEXT" in mevcut_motorlar else "BLENDER_EEVEE"
    scene.render.resolution_x = 270 if TEST_MODU_HIZLI_RENDER else 500
    scene.render.resolution_y = 520 if TEST_MODU_HIZLI_RENDER else 960
    scene.render.image_settings.file_format = "PNG"

    # İki kameradan render al
    scene.camera = cam_orto
    scene.render.filepath = os.path.join(orto_klasor, "frame_")
    bpy.ops.render.render(animation=True)

    scene.camera = cam_izo
    scene.render.filepath = os.path.join(izo_klasor, "frame_")
    bpy.ops.render.render(animation=True)

    # ==========================================================================
    # 4. VIDEO SEQUENCE EDITOR (VSE) İLE ÇİFT GÖRÜNÜŞ + BİLGİ KARTLI MP4
    # ==========================================================================
    vse_sahne = bpy.data.scenes.new("VSE_Kompozit")
    vse_sahne.sequence_editor_create()
    seq = vse_sahne.sequence_editor
    # Blender 5.0+ 'strips', 3.x/4.x 'sequences' kullanır
    strips = seq.strips if hasattr(seq, "strips") else seq.sequences

    vse_fps = int(FPS * YAVAS_CEKIM_CARPANI) if int(FPS * YAVAS_CEKIM_CARPANI) >= 8 else 12
    vse_sahne.render.fps = vse_fps
    vse_sahne.render.resolution_x = 1080
    vse_sahne.render.resolution_y = 1920
    vse_sahne.frame_start = 1
    vse_sahne.frame_end = toplam_kare

    bg_strip = strips.new_effect(
        name="ArkaPlan", type="COLOR", channel=1, frame_start=1, frame_end=toplam_kare + 1
    )
    bg_strip.color = (0.05, 0.09, 0.22)

    orto_dosyalar = [f"frame_{i:04d}.png" for i in range(1, toplam_kare + 1)]
    izo_dosyalar = [f"frame_{i:04d}.png" for i in range(1, toplam_kare + 1)]

    s_orto = strips.new_image(
        name="OrtoPanel", filepath=os.path.join(orto_klasor, orto_dosyalar[0]), channel=2, frame_start=1
    )
    for d in orto_dosyalar[1:]:
        s_orto.elements.append(d)
    s_orto.transform.offset_x = -265
    s_orto.transform.offset_y = 30

    s_izo = strips.new_image(
        name="IzoPanel", filepath=os.path.join(izo_klasor, izo_dosyalar[0]), channel=3, frame_start=1
    )
    for d in izo_dosyalar[1:]:
        s_izo.elements.append(d)
    s_izo.transform.offset_x = 265
    s_izo.transform.offset_y = 30

    def yazi_ekle(isim, metin, x, y, boyut, renk=(1, 1, 1, 1), kanal=5, bas=1, bit=toplam_kare + 1):
        t = strips.new_effect(name=isim, type="TEXT", channel=kanal, frame_start=bas, frame_end=bit)
        t.text = metin
        t.font_size = boyut
        t.color = renk
        t.location = (x, y)
        if hasattr(t, "align_x"):
            t.align_x = "CENTER"
        elif hasattr(t, "alignment_x"):
            t.alignment_x = "CENTER"
        return t

    yazi_ekle("Baslik", "Hurda Sıkışması — İki Görünüşte İnceleme", 0.5, 0.89, 44, (1, 1, 1, 1), kanal=5)
    yazi_ekle("AltBaslik", f"Aynı simülasyon · {YAVAS_CEKIM_CARPANI:.2f}x yavaş çekim", 0.5, 0.855, 28, (0.65, 0.80, 1.0, 1), kanal=6)
    yazi_ekle("EtiketOrto", "Ortogonal görünüş", 0.255, 0.78, 28, (0.95, 0.95, 0.95, 1), kanal=7)
    yazi_ekle("EtiketIzo", "İzometrik görünüş", 0.745, 0.78, 28, (0.95, 0.95, 0.95, 1), kanal=8)

    if sikisma_karesi:
        yazi_ekle(
            "Uyari",
            "TAKILDI: Çapraz / Tava İçi Sıkışma Tespit Edildi",
            0.5, 0.21, 34, (1.0, 0.35, 0.45, 1),
            kanal=9, bas=sikisma_karesi, bit=toplam_kare + 1
        )

    yazi_ekle(
        "Metrikler",
        f"Sürtünme: μs = {SURTUNME_KATSAYISI:.2f}   |   Tava Eğimi: {TAVA_EGIMI_DERECE:.0f}°   |   Ref. Hız: {son_hiz:.3f} m/s",
        0.5, 0.11, 30, (1.0, 1.0, 1.0, 1), kanal=10
    )

    cikti_mp4 = os.path.join(CIKTI_KLASORU, "hurda_analiz_cikti.mp4")
    vse_sahne.render.image_settings.file_format = "FFMPEG"
    vse_sahne.render.ffmpeg.format = "MPEG4"
    vse_sahne.render.ffmpeg.codec = "H264"
    vse_sahne.render.ffmpeg.constant_rate_factor = "MEDIUM"
    vse_sahne.render.filepath = cikti_mp4

    print(f"MP4 video birleştiriliyor: {cikti_mp4}")
    with bpy.context.temp_override(scene=vse_sahne):
        bpy.ops.render.render(animation=True)
    print("Tamamlandı!")


if __name__ == "__main__":
    main()