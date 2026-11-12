# Próxima execução

A baseline é a versão rápida de geometria original que preferiste. Há quatro
execuções reais concluídas, entre **11,22 e 11,38 s**.

Selecionar **Real** no Studio. Na pasta `entrega`:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\executar.ps1 -Perfil baseline -Acao real
```

O comando inicia aproximação e swing sem confirmação escrita adicional.
O teto TCP mantém-se em 50 cm/s, com limites do controlador e registo de cada ensaio.

- [Execução e candidato](EXECUTAR_REAL_20261112.md).
- [Vídeos, gráficos e comparação](AFINACAO_DOWNSWING.md).
- [Perfis ativos](config/workflow.json).
- [Código histórico compactado](archive/README.md).

A baseline continua selecionada. O candidato V3 melhorou no Docker, mas ainda trava
 e não tem revisão no controlador atribuído, ao qual já não estamos ligados.
