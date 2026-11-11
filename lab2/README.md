# IST Robotics — Laboratório 2

As duas versões estão separadas e ao mesmo nível:

- [entrega/](entrega/README.md): versão para entrega; começar por aqui.
- [research/](research/README.md): versão completa de investigação e preparação.

Cada pasta contém o seu código, testes, configurações, documentação e evidência.
O [enunciado](lab_2_2026.pdf) e o ambiente Python `.venv/` ficam na raiz. Os
backups e as entregas anteriores ficam exclusivamente em `.preservation/`.

No PowerShell, a partir desta pasta:

```powershell
.\entrega\lab.cmd fk
.\entrega\lab.cmd simulate
.\entrega\lab.cmd ik
.\entrega\lab.cmd robot
.\research\lab.cmd check --tests
```

Os comandos por defeito são offline e não movem o robô. O ensaio físico
definitivo do swing atual continua pendente.

Instalação (se necessária):

```powershell
powershell -ExecutionPolicy Bypass -File .\entrega\setup_lab.ps1
```

O [mapa do código](entrega/docs/CODIGO.md) explica responsabilidades, unidades
e proteções. O Python próprio das duas versões está documentado em português;
os modelos e bibliotecas de terceiros mantêm os seus fontes e licenças originais.
