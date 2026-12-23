# Compiler MecaSim.exe en ligne (GitHub, gratuit)

GitHub compile l'application sur un ordinateur Windows propre : il n'y a rien à installer sur votre PC. Il faut seulement un compte GitHub gratuit.

## Étapes (environ 20 minutes, dont 10 à 15 d'attente)

1. **Créer un compte** sur https://github.com, s'il n'existe pas déjà.
2. **Créer un dépôt** : bouton **New** (ou https://github.com/new). Nom : `MecaSim`. Choisissez **Public** : la compilation et le stockage du résultat sont alors gratuits et sans limite. Cochez « Add a README file », puis cliquez sur **Create repository**.
3. **Déposer les fichiers** : sur la page du dépôt, cliquez sur **Add file ▸ Upload files**. Faites glisser **tout le contenu** du dossier `MecaSim_auto-py-to-exe`, y compris les dossiers `mecasim`, `exemples` et `.github`. Cliquez ensuite sur **Commit changes**.
   - Si le dossier `.github` ne se dépose pas (il commence par un point), créez le fichier à la main. Cliquez sur **Add file ▸ Create new file**, nommez-le `.github/workflows/compiler-exe.yml` (les « / » créent les dossiers), collez le contenu du fichier du même nom, puis cliquez sur **Commit changes**.
4. **La compilation démarre toute seule.** Dans l'onglet **Actions**, l'exécution « Compiler MecaSim.exe » apparaît. On peut aussi la relancer avec **Run workflow**. Elle dure 10 à 15 minutes.
5. **Télécharger** : quand la pastille est verte ✓, cliquez sur l'exécution. En bas de la page, rubrique **Artifacts**, cliquez sur **MecaSim-Windows** pour télécharger le zip.
6. **Décompresser** le zip dans un dossier, par exemple `C:\MecaSim`, puis lancer `MecaSim.exe`. Les exemples sont dans le sous-dossier `exemples`.

Le zip reste disponible 7 jours ; vous pouvez relancer la compilation à tout moment (Actions ▸ Run workflow). Le serveur vérifie lui-même l'exécutable (autotest) avant de le mettre à disposition : une pastille verte garantit qu'il démarre et calcule correctement.

## En cas d'échec (pastille rouge ✗)

Cliquez sur l'exécution, puis sur l'étape marquée en rouge, et copiez les dernières lignes du message d'erreur : elles suffisent pour trouver la correction.
