# Teste NAM A2-Lite na Ampero Mini (firmware NÃO OFICIAL)

Arquivo: `out/Ampero_Mini_V2.2_NAM-A2-Lite_TESTE_NAO_OFICIAL.bin`.
O firmware de fábrica para voltar ao normal é `Tools/Output/Ampero_Mini_firmware_V2.2_20261130.bin`, idêntico ao oficial V2.2 da Hotone.

## Antes de gravar

1. No Ampero Editor, faça backup com **Export All Patches**. Guarde também os seus IRs e Sound Clones, e anote as configurações do GLOBAL.
2. Desligue o **GLOBAL EQ** (OFF).
3. Deixe o slot **Sound Clone 10** vazio. Esta versão toca o NAM nesse slot.

## Gravar

1. Feche o editor e desconecte a fonte e o USB da pedaleira.
2. Segure o **footswitch 1** e ligue a fonte. A pedaleira entra no modo de atualização.
3. Ligue o USB direto no PC, sem hub, e abra o Ampero Editor.
4. Clique em **Update**, escolha o `.bin` e espere a mensagem de sucesso. Não desligue a pedaleira nem feche o editor durante a gravação.
5. Desligue e ligue a pedaleira de novo.

**Se ela não ligar:** repita os passos 1 a 4 com o arquivo de fábrica.

Esse procedimento vem de projetos da comunidade (Dubshift, HSM), não de documentação da Hotone. Ninguém mostrou em público uma recuperação depois de uma gravação que deu errado.

## Testar

1. Escolha **Sound Clone 10** no bloco AMP, com o CAB ligado, e toque.
2. Knobs:
   - **Gain:** nível de entrada no amp, ±20 dB.
   - **VOL:** nível de saída, ±20 dB.
   - **Bass, Middle e Treble:** ±12 dB em 120 Hz, 750 Hz e 3 kHz. Na posição 50, não mudam nada.
3. **Se todos os efeitos se calarem de repente,** a CPU do DSP passou do limite e a proteção da própria Hotone agiu. Trocar de preset reativa os efeitos.
4. Anote os resultados:
   - se o som vem sem cortes, com o AMP sozinho e com mais efeitos ligados;
   - quantos e quais efeitos dá para ligar junto antes de cortar.

A estimativa de PC diz que o NAM sozinho usa entre 62% e 90% do DSP. O número certo só sai na pedaleira.
