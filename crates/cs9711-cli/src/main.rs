//! `cs9711ctl` — CLI tool for Chipsailing CS9711 USB fingerprint readers.

use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process;

use cs9711_core::usb::{list_supported_devices, LibusbTransport};
use cs9711_core::{
    sigfm, Cs9711Device, Error, FingerprintTemplate, GrayImage, DEFAULT_MATCH_THRESHOLD,
};

fn default_store_dir() -> PathBuf {
    let home = env::var("HOME").unwrap_or_else(|_| ".".into());
    PathBuf::from(home).join(".local/share/cs9711/templates")
}

fn template_path(name: &str) -> PathBuf {
    default_store_dir().join(format!("{name}.cs97"))
}

fn print_usage() {
    println!(
        "cs9711ctl — driver CLI em Rust para leitor biométrico Chipsailing CS9711 (2541:0236 / 2541:9711)

Uso:
  cs9711ctl probe                          Lista leitores CS9711 conectados
  cs9711ctl init                           Testa handshake INIT/RESET com o sensor
  cs9711ctl capture <saida.pgm> [timeout]  Captura uma digital e salva em PGM (timeout em ms, padrão 15000)
  cs9711ctl enroll <nome> [estagios]       Cadastra uma digital (padrão: 10 toques)
  cs9711ctl verify <nome> [threshold]      Verifica um toque contra a digital cadastrada
  cs9711ctl list                           Lista digitais cadastradas localmente
  cs9711ctl delete <nome>                  Remove uma digital cadastrada
  cs9711ctl match-files <a.pgm> <b.pgm>    Compara duas imagens PGM usando o matcher SIGFM"
    );
}

fn format_hex(bytes: &[u8]) -> String {
    bytes
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect::<Vec<_>>()
        .join(" ")
}

fn cmd_probe() -> Result<(), Box<dyn std::error::Error>> {
    let devices = list_supported_devices()?;
    if devices.is_empty() {
        println!("Nenhum leitor CS9711 encontrado (esperado 2541:0236 ou 2541:9711).");
        process::exit(1);
    }
    for d in devices {
        println!(
            "Encontrado: {:04x}:{:04x} (bus {:03}, dev {:03}, bcdDevice {:04x})",
            d.vid, d.pid, d.bus, d.address, d.bcd_device
        );
    }
    Ok(())
}

fn cmd_init() -> Result<(), Box<dyn std::error::Error>> {
    let transport = LibusbTransport::open_first()?;
    let info = transport.info().clone();
    let mut dev = Cs9711Device::new(transport);
    let report = dev.init()?;
    println!(
        "Dispositivo {:04x}:{:04x} (bus {:03}, dev {:03}) inicializado.",
        info.vid, info.pid, info.bus, info.address
    );
    println!("Resposta INIT: [{}]", format_hex(&report.raw_response));
    println!("Status esperado: {}", report.matched_expected);
    println!("Recuperação por RESET usada: {}", report.used_recovery);
    Ok(())
}

fn cmd_capture(out_path: &str, timeout_ms: u32) -> Result<(), Box<dyn std::error::Error>> {
    let transport = LibusbTransport::open_first()?;
    let mut dev = Cs9711Device::new(transport);
    dev.init()?;
    println!("Encoste o dedo no leitor CS9711 (timeout {} ms)...", timeout_ms);
    let img = dev.capture_image(timeout_ms)?;
    let kp = sigfm::extract(&img);
    let pgm = img.to_pgm();
    fs::write(out_path, pgm)?;
    println!(
        "Captura salva em {out_path} ({}x{}, dedo={}, qualidade={:.2}, keypoints={})",
        img.width,
        img.height,
        img.has_finger(),
        img.quality_score(),
        kp.keypoint_count()
    );
    Ok(())
}

fn cmd_enroll(name: &str, stages: usize) -> Result<(), Box<dyn std::error::Error>> {
    if name.contains('/') || name.is_empty() {
        return Err("nome de template inválido".into());
    }
    let dir = default_store_dir();
    fs::create_dir_all(&dir)?;

    let transport = LibusbTransport::open_first()?;
    let mut dev = Cs9711Device::new(transport);
    dev.init()?;

    let mut tpl = FingerprintTemplate::default();
    let mut collected = 0usize;

    println!("Iniciando cadastro '{name}' ({stages} toques). Mova levemente o dedo a cada toque.");
    while collected < stages {
        println!("[{}/{}] Encoste o dedo no leitor...", collected + 1, stages);
        match dev.capture_image(20_000) {
            Ok(img) => {
                if !img.has_finger() {
                    println!("  -> Imagem sem digital clara (qualidade {:.2}), tente novamente.", img.quality_score());
                    continue;
                }
                let info = sigfm::extract(&img);
                if info.keypoint_count() < 8 {
                    println!("  -> Poucos pontos ({}), pressione melhor o dedo.", info.keypoint_count());
                    continue;
                }
                let kp_count = info.keypoint_count();
                tpl.add_sample(info);
                collected += 1;
                println!("  -> OK ({collected}/{stages}, qualidade={:.2}, keypoints={kp_count})", img.quality_score());
            }
            Err(Error::Timeout) => {
                println!("  -> Tempo esgotado, tente novamente.");
            }
            Err(e) => return Err(e.into()),
        }
    }

    let path = template_path(name);
    let data = tpl.serialize();
    fs::write(&path, &data)?;
    println!("Digital '{name}' salva em {} ({} bytes).", path.display(), data.len());
    Ok(())
}

fn cmd_verify(name: &str, threshold: u32) -> Result<(), Box<dyn std::error::Error>> {
    let path = template_path(name);
    let bytes = fs::read(&path)?;
    let tpl = FingerprintTemplate::deserialize(&bytes)?;

    let transport = LibusbTransport::open_first()?;
    let mut dev = Cs9711Device::new(transport);
    dev.init()?;

    println!("Verificando '{name}' ({} amostras, threshold {threshold}). Encoste o dedo...", tpl.sample_count());
    let img = dev.capture_image(20_000)?;
    if !img.has_finger() {
        println!("Imagem sem digital válida.");
        process::exit(2);
    }
    let probe = sigfm::extract(&img);
    let result = tpl.verify(&probe, threshold);
    println!(
        "Resultado: {} (melhor score={}, threshold={}, keypoints={})",
        if result.matched { "MATCH" } else { "NO-MATCH" },
        result.best_score,
        threshold,
        probe.keypoint_count()
    );
    if !result.matched {
        process::exit(1);
    }
    Ok(())
}

fn cmd_list() -> Result<(), Box<dyn std::error::Error>> {
    let dir = default_store_dir();
    if !dir.exists() {
        println!("Nenhuma digital cadastrada.");
        return Ok(());
    }
    let mut count = 0usize;
    for entry in fs::read_dir(&dir)? {
        let entry = entry?;
        let path = entry.path();
        if path.extension().and_then(|s| s.to_str()) == Some("cs97") {
            let name = path
                .file_stem()
                .and_then(|s| s.to_str())
                .unwrap_or("?");
            let bytes = fs::read(&path)?;
            match FingerprintTemplate::deserialize(&bytes) {
                Ok(tpl) => println!("{name} — {} amostras ({} bytes)", tpl.sample_count(), bytes.len()),
                Err(e) => println!("{name} — CORROMPIDO ({e})"),
            }
            count += 1;
        }
    }
    if count == 0 {
        println!("Nenhuma digital cadastrada.");
    }
    Ok(())
}

fn cmd_delete(name: &str) -> Result<(), Box<dyn std::error::Error>> {
    let path = template_path(name);
    if !path.exists() {
        return Err(format!("template '{name}' não encontrado em {}", path.display()).into());
    }
    fs::remove_file(&path)?;
    println!("Digital '{name}' removida.");
    Ok(())
}

fn cmd_match_files(path_a: &str, path_b: &str) -> Result<(), Box<dyn std::error::Error>> {
    let a = GrayImage::from_pgm(&fs::read(Path::new(path_a))?)?;
    let b = GrayImage::from_pgm(&fs::read(Path::new(path_b))?)?;
    let ia = sigfm::extract(&a);
    let ib = sigfm::extract(&b);
    let score = sigfm::match_score(&ia, &ib);
    let matched = score >= DEFAULT_MATCH_THRESHOLD;
    println!(
        "score={score} threshold={DEFAULT_MATCH_THRESHOLD} resultado={} (kp_a={}, kp_b={})",
        if matched { "MATCH" } else { "NO-MATCH" },
        ia.keypoint_count(),
        ib.keypoint_count()
    );
    if !matched {
        process::exit(1);
    }
    Ok(())
}

fn main() {
    let args: Vec<String> = env::args().collect();
    if args.len() < 2 {
        print_usage();
        process::exit(2);
    }

    let res = match args[1].as_str() {
        "probe" => cmd_probe(),
        "init" => cmd_init(),
        "capture" => {
            if args.len() < 3 {
                print_usage();
                process::exit(2);
            }
            let timeout = args
                .get(3)
                .and_then(|s| s.parse::<u32>().ok())
                .unwrap_or(15_000);
            cmd_capture(&args[2], timeout)
        }
        "enroll" => {
            if args.len() < 3 {
                print_usage();
                process::exit(2);
            }
            let stages = args
                .get(3)
                .and_then(|s| s.parse::<usize>().ok())
                .unwrap_or(10);
            cmd_enroll(&args[2], stages)
        }
        "verify" => {
            if args.len() < 3 {
                print_usage();
                process::exit(2);
            }
            let threshold = args
                .get(3)
                .and_then(|s| s.parse::<u32>().ok())
                .unwrap_or(DEFAULT_MATCH_THRESHOLD);
            cmd_verify(&args[2], threshold)
        }
        "list" => cmd_list(),
        "delete" => {
            if args.len() < 3 {
                print_usage();
                process::exit(2);
            }
            cmd_delete(&args[2])
        }
        "match-files" => {
            if args.len() < 4 {
                print_usage();
                process::exit(2);
            }
            cmd_match_files(&args[2], &args[3])
        }
        "-h" | "--help" | "help" => {
            print_usage();
            Ok(())
        }
        other => {
            eprintln!("Comando desconhecido: {other}");
            print_usage();
            process::exit(2);
        }
    };

    if let Err(err) = res {
        eprintln!("Erro: {err}");
        process::exit(1);
    }
}
