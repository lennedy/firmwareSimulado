# SensorBase virtual

Container MQTT para testar o dispositivo de nível de água definido atualmente em `SensorBase/src/main.cpp` e `SensorNivel`.

## Comportamento simulado

- Usa `NOME_CLIENTE`, `NOME_TOPICO` e as credenciais MQTT do header incluído pelo `main.cpp`; variáveis de ambiente podem sobrescrevê-los. O `.env.example` usa `cm/medidor_nivel` e `sensorbase-virtual-01`.
- Segue `anexarMac=true` da classe base. O identificador recebe um MAC virtual estável: `sensorbase-virtual-01-020000000001`.
- Escuta `<base>/<id>/cmd`, publica estado em `<base>/<id>`, medições em `<base>/<id>/medicao` e disponibilidade em `<base>/<id>/available`.
- Publica `online` retido, configura LWT `offline` retido e acompanha os intervalos padrão de estado e disponibilidade da classe base.
- Simula a senoide de `SimuladorSenoide` e a janela de média de `SensorNivel`. Cada envelope `/medicao` contém itens separados com `code=nivel_agua` e `code=nivel_media`, como exige o contrato do sistema.
- Incrementa o `id` em cada mensagem `/medicao` e persiste a sequência no volume Docker `sensorbase-virtual-data`, sem reiniciá-la quando o container reinicia.
- Publica medições a cada `MEASUREMENT_INTERVAL_SECONDS` (padrão: 60 segundos). O estado do dispositivo continua no intervalo próprio da classe base.
- Recebe comandos de até 512 bytes. O `atuador()` atual é vazio, então os comandos são registrados sem ação.
- Anuncia via Home Assistant Discovery somente a entidade RSSI definida na classe base.

RSSI, heap e stack são sintéticos. O modelo lê novamente os fontes do sensor a cada publicação. Mudanças nos parâmetros da senoide, no filtro ou nos campos de `montarMedicao()` entram na publicação seguinte. Para mudar a frequência, configure `MEASUREMENT_INTERVAL_SECONDS` no `.env` e execute `docker compose up -d`; não é necessário reconstruir a imagem.

## Iniciar

```sh
cd /home/lennedy/software/firmwares/firmwareVirtual
cp .env.example .env
# Ajuste .env para o broker e para os tópicos do seu sistema.
docker compose up -d --build
docker compose logs -f sensorbase-virtual
```

O compose monta `../SensorBase` como somente leitura em `/sensorbase`, sem copiar o firmware para a imagem. O padrão `host.docker.internal:1883` acessa um broker publicado no host. Para um broker em outra rede Docker, use `MQTT_HOST` com o nome DNS do serviço e conecte ambos à mesma rede.

Parar o container:

```sh
docker compose down
```

## Observação sobre o firmware atual

O simulador segue o dispositivo `SensorNivel` e o contrato documentado no README do firmware. Na cópia atual do código, `main.cpp` inclui `DadosMqtt_ifrn.h`, que não está presente; e a biblioteca `DispositivoBase` disponível não declara/implementa `montarMedicao()` nem `horarioEpoch()` usados por `SensorNivel`. Portanto, essa revisão do firmware não parece compilável como está. O container implementa o tópico `/medicao` descrito no README e a intenção expressa pelo código de `SensorNivel`; para reproduzir exatamente o firmware executável, esses pontos precisam estar alinhados no firmware real.
