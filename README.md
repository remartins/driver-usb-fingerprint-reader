# Driver Rust para Chipsailing CS9711 (`2541:0236` / `2541:9711`)

Driver completo em **Rust** (zero dependências externas do `crates.io` e zero OpenCV) com plugin nativo **`libfprint-2-tod1`** e CLI **`cs9711ctl`**, empacotado em `.deb` para Debian, Ubuntu e **Linux Mint 22.3**.

## Dispositivo suportado
- **Chipsailing CS9711Fingprint** (`2541:0236`) e variante embarcada (`2541:9711`)
- Endpoints: Bulk OUT `0x01`, Bulk IN `0x81`
- Frame bruto: `8000 + 24 = 8024` bytes (`34×236` intercalado → imagem grayscale `68×118`)

## Arquitetura
- `crates/cs9711-core` — biblioteca Rust:
  - `protocol.rs`: comandos `INIT`/`RESET`/`SCAN`, recuperação automática após timeout, desintercalação `34×236 → 68×118` e trait `UsbTransport`.
  - `image.rs`: normalização percentil, realce de contraste local, detecção de dedo, qualidade, filtro Gaussiano e I/O PGM `P5`.
  - `sigfm.rs`: matcher **SIGFM** em Rust puro (DoG SIFT multi-oitava + descritor 128-dim + teste de razão de Lowe + consistência geométrica).
  - `template.rs`: serialização binária multi-amostra com integridade **CRC32**.
  - `usb.rs`: wrapper seguro de `libusb-1.0` com leitura bulk IN assíncrona antes do comando `SCAN`.
  - `ffi.rs`: ABI C para o shim `libfprint-2-tod-1`.
- `crates/cs9711-cli` — utilitário `cs9711ctl`.
- `tod-plugin/` — shim `libfprint-2-tod-cs9711.so` (subclasse direta de `FpDevice`, não substitui o `libfprint-2-2` do sistema).
- `packaging/` — scripts e metadados para geração do pacote `.deb` + regras `udev`.

## Compilar e testar
```bash
sudo apt install -y rustc cargo libusb-1.0-0-dev libfprint-2-tod-dev
cargo test --workspace
./packaging/build-deb.sh
```

## Instalar no Linux Mint / Debian / Ubuntu
```bash
sudo dpkg -i target/deb/libfprint-2-tod-cs9711_0.1.0_amd64.deb
```

O pacote instala:
- `/usr/lib/x86_64-linux-gnu/libfprint-2/tod-1/libfprint-2-tod-cs9711.so`
- `/usr/bin/cs9711ctl`
- `/lib/udev/rules.d/60-libfprint-2-tod-cs9711.rules`

## Uso
### Via Fingwit / fprintd (nativo no Linux Mint 22.3)
Após instalar o `.deb` (e reconectar o leitor USB para aplicar a regra `udev`):
```bash
fprintd-enroll
fprintd-verify
```
Você também pode abrir o aplicativo **Fingwit** (Leitor de Impressões Digitais) no menu do Linux Mint e ativar a autenticação para login / `sudo` / desbloqueio de tela:
```bash
sudo pam-auth-update
```

### Via CLI `cs9711ctl`
```bash
cs9711ctl probe
cs9711ctl init
cs9711ctl capture digital.pgm
cs9711ctl enroll indicador 10
cs9711ctl verify indicador
cs9711ctl list
cs9711ctl delete indicador
```

## Remoção
```bash
sudo dpkg -r libfprint-2-tod-cs9711
```
