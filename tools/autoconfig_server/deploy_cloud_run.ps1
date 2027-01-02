# Builds the server's image here, pushes it to Google's Artifact Registry and runs it on Cloud Run.
# Needs Docker, the gcloud CLI signed in (gcloud auth login) and a project with billing enabled.
#
#   .\tools\autoconfig_server\deploy_cloud_run.ps1 -Project my-project-id
#
# The service is reachable by anyone on the internet, and asks for the API key in .env before it searches.
# With -Public it searches for anyone, without a key. Deploying again without -Public asks for the key again.

param(
    [Parameter(Mandatory = $true)][string]$Project,
    [string]$Region = 'europe-west1',
    [string]$Service = 'autoconfig-server',
    [string]$Repository = 'autoconfig',
    [switch]$Public
)

$here = $PSScriptRoot
$root = Split-Path (Split-Path $here)

function Assert-Done([string]$what) {
    if ($LASTEXITCODE -ne 0) { throw "$what failed (exit code $LASTEXITCODE)" }
}

foreach ($tool in 'gcloud', 'docker') {
    if (-not (Get-Command $tool -ErrorAction SilentlyContinue)) { throw "$tool is not installed or not on PATH" }
}

# The key, shared with docker compose; made once and kept out of git.
$settings = 'PUBLIC=1'
if (-not $Public) {
    $envFile = Join-Path $here '.env'
    $key = $null
    if (Test-Path $envFile) {
        $line = Get-Content $envFile | Where-Object { $_ -match '^API_KEY=' } | Select-Object -First 1
        if ($line) { $key = $line.Substring(8).Trim() }
    }
    if (-not $key) {
        $bytes = New-Object byte[] 24
        [Security.Cryptography.RandomNumberGenerator]::Create().GetBytes($bytes)
        $key = -join ($bytes | ForEach-Object { $_.ToString('x2') })
        Add-Content -Path $envFile -Value "API_KEY=$key" -Encoding ascii
        Write-Host "Made a new API key in $envFile"
    }
    if ($key -notmatch '^[A-Za-z0-9_-]{16,}$') { throw 'API_KEY needs 16 or more letters, digits, - or _' }
    $settings = "API_KEY=$key"
}

gcloud services enable run.googleapis.com artifactregistry.googleapis.com --project $Project
Assert-Done 'Enabling the services'

$found = gcloud artifacts repositories list --project $Project --location $Region --format 'value(name)'
Assert-Done 'Listing the repositories'
if (-not ($found -match "(^|/)$Repository$")) {
    gcloud artifacts repositories create $Repository --project $Project --location $Region --repository-format docker
    Assert-Done 'Creating the repository'
}

$registry = "$Region-docker.pkg.dev"
$image = "$registry/$Project/$Repository/$Service"
gcloud auth configure-docker $registry --quiet
Assert-Done 'Signing Docker in'
# Without provenance one push is one manifest, so an old one can be deleted on its own.
docker build --platform linux/amd64 --provenance=false -f (Join-Path $here 'Dockerfile') -t $image $root
Assert-Done 'Building the image'
docker push $image
Assert-Done 'Pushing the image'

# One instance at most, and none while idle, so that a flood of requests cannot run up a bill.
gcloud run deploy $Service --project $Project --region $Region --image $image --port 5124 `
    --allow-unauthenticated --memory 512Mi --cpu 1 --min-instances 0 --max-instances 1 `
    --concurrency 4 --timeout 60 --set-env-vars $settings
Assert-Done 'Deploying'

# Delete this service's older images: each one counts towards the storage bill. Only after a successful
# deployment, and nothing at all unless the new image is found.
# Docker knows the digest it pushed. gcloud's "images describe" asks other services too, and can be rate limited.
$pushed = docker image inspect $image --format '{{range .RepoDigests}}{{println .}}{{end}}'
Assert-Done 'Reading the new image'
$new = $pushed | Where-Object { $_ -like "$image@sha256:*" } | Select-Object -First 1
if (-not $new) { throw 'The new image has no digest: no old image was deleted' }
$new = ($new -split '@')[1]
$listed = gcloud artifacts docker images list $image --project $Project --format 'value(version)'
Assert-Done 'Listing the images'
foreach ($old in $listed | Where-Object { $_ -match '^sha256:' -and $_ -ne $new }) {
    gcloud artifacts docker images delete "$image@$old" --project $Project --delete-tags --quiet
    if ($LASTEXITCODE -ne 0) { Write-Warning "Could not delete the old image $old" }
}

$url = gcloud run services describe $Service --project $Project --region $Region --format 'value(status.url)'
Assert-Done 'Reading the address'
Write-Host ''
Write-Host "server_url: $url"
if ($Public) {
    Write-Host 'api_key: none needed, anyone can use this server'
} else {
    Write-Host "api_key: the API_KEY in $envFile"
}
